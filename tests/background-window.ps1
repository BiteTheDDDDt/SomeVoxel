# Vulkan needs a real Windows display driver. Start each test on a fresh
# desktop in this session. Never activate it, even for older game packages
# that try to grab focus. If isolation fails, do not launch on the input desktop.
if (-not ('SomeVoxel.Tests.BackgroundWindow' -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.ComponentModel;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;

namespace SomeVoxel.Tests {
    public static class BackgroundWindow {
        [StructLayout(LayoutKind.Sequential, CharSet=CharSet.Unicode)]
        struct StartupInfo {
            public int size;
            public string reserved, desktop, title;
            public int x, y, width, height, xChars, yChars, fill, flags;
            public short show, reservedLength;
            public IntPtr reservedData, stdin, stdout, stderr;
        }
        [StructLayout(LayoutKind.Sequential)]
        struct ProcessInfo {
            public IntPtr process, thread;
            public int processId, threadId;
        }

        [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
        static extern IntPtr CreateDesktop(string name, IntPtr device, IntPtr mode,
            uint flags, uint access, IntPtr attributes);
        [DllImport("user32.dll")]
        static extern bool CloseDesktop(IntPtr handle);
        [DllImport("kernel32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
        static extern bool CreateProcess(string file, StringBuilder command, IntPtr processAttributes,
            IntPtr threadAttributes, bool inherit, uint flags, IntPtr environment,
            string directory, ref StartupInfo startup, out ProcessInfo info);
        [DllImport("kernel32.dll", SetLastError=true)]
        static extern uint WaitForSingleObject(IntPtr process, uint timeout);
        [DllImport("kernel32.dll", SetLastError=true)]
        static extern bool GetExitCodeProcess(IntPtr process, out int result);
        [DllImport("kernel32.dll", SetLastError=true)]
        static extern bool TerminateProcess(IntPtr process, uint result);
        [DllImport("kernel32.dll")]
        static extern bool CloseHandle(IntPtr handle);

        // CreateProcess takes a single command line. Quote each argument
        // independently, doubling backslashes only before a literal or closing quote.
        static string Quote(string value) {
            var text = new StringBuilder("\"");
            int slashes = 0;
            foreach (char c in value) {
                if (c == '\\') { slashes++; continue; }
                text.Append('\\', c == '"' ? 2 * slashes + 1 : slashes).Append(c);
                slashes = 0;
            }
            return text.Append('\\', 2 * slashes).Append('"').ToString();
        }

        public static int Run(string file, string[] arguments, uint timeout) {
            var name = "SomeVoxelTest-" + Guid.NewGuid().ToString("N");
            // Read/write desktop objects, create windows and menus, enumerate.
            // Deliberately omit DESKTOP_SWITCHDESKTOP.
            const uint access = 0x01 | 0x02 | 0x04 | 0x40 | 0x80;
            var desktop = CreateDesktop(name, IntPtr.Zero, IntPtr.Zero, 0, access, IntPtr.Zero);
            if (desktop == IntPtr.Zero) throw new Win32Exception();
            try {
                var start = new StartupInfo { size = Marshal.SizeOf(typeof(StartupInfo)),
                    desktop = name, flags = 1, show = 0 }; // STARTF_USESHOWWINDOW, SW_HIDE
                var line = new StringBuilder(Quote(file)).Append(" --audio-driver Dummy");
                foreach (string arg in arguments) line.Append(' ').Append(Quote(arg));
                ProcessInfo info;
                if (!CreateProcess(file, line, IntPtr.Zero, IntPtr.Zero, false, 0, IntPtr.Zero,
                        Path.GetDirectoryName(file), ref start, out info))
                    throw new Win32Exception();
                CloseHandle(info.thread);
                try {
                    uint state = WaitForSingleObject(info.process, timeout);
                    if (state == 258) {
                        if (!TerminateProcess(info.process, 1)) throw new Win32Exception();
                        WaitForSingleObject(info.process, 5000);
                        throw new TimeoutException("Background test exceeded " + timeout + " ms.");
                    }
                    if (state != 0) throw new Win32Exception();
                    int result;
                    if (!GetExitCodeProcess(info.process, out result)) throw new Win32Exception();
                    return result;
                } finally {
                    CloseHandle(info.process);
                }
            } finally {
                CloseDesktop(desktop);
            }
        }
    }
}
'@
}

function Invoke-BackgroundLab([string]$Executable, [string[]]$Options, [uint32]$TimeoutMs) {
    $binary = (Get-Item -LiteralPath $Executable -ErrorAction Stop).FullName
    [SomeVoxel.Tests.BackgroundWindow]::Run($binary, $Options, $TimeoutMs)
}
