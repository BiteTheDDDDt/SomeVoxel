// Independent host implementation of the one-round basic schedule for matched-cost and ordering checks.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <omp.h>

using Floats = std::array<float,3>;
namespace fs = std::filesystem;
template<class T> std::vector<T> load(const fs::path &f, size_t n) {
    std::vector<T> a(n);
    std::ifstream s(f,std::ios::binary);
    s.read(reinterpret_cast<char *>(a.data()),n*sizeof(T));
    if (!s) throw std::runtime_error("Bad input " + f.string());
    return a;
}
template<class T> void write(const fs::path &f, const std::vector<T> &a) {
    std::ofstream s(f,std::ios::binary);
    s.write(reinterpret_cast<const char *>(a.data()),a.size()*sizeof(T));
    if (!s) throw std::runtime_error("Bad output " + f.string());
}
int main(int argc, char **argv) try {
    if (argc != 4) throw std::runtime_error("Expected input, output and worker count; metadata on stdin");
    fs::path root = argv[1], out = argv[2];
    fs::create_directories(out);
    omp_set_dynamic(0);
    omp_set_num_threads(std::stoi(argv[3]));
    int n, steps;
    std::array<int,3> dims, origin;
    std::cin >> n >> steps;
    for (auto &d : dims) std::cin >> d;
    for (auto &o : origin) std::cin >> o;
    const int width=dims[0], depth=dims[2], layer=width*depth;
    auto pos = load<int>(root/"position.i32",n);
    std::vector<int> previous(n);
    auto vel = load<Floats>(root/"velocity.f32",n);
    auto travel = load<Floats>(root/"travel.f32",n);
    auto cell = load<int>(root/"cells.i32",size_t(layer)*dims[1]);
    constexpr float dt = 1.f/120.f, h = 0.01f;
    std::array<int,3> strides{1,layer,width};
    std::ofstream log(out/"ticks-ms.txt");
    std::ofstream event_log(out/"events.txt");
    std::array<uint64_t,5> total{};
    for (int t=0; t<steps; ++t) {
        Floats field;
        int pull;
        if (!(std::cin >> field[0] >> field[1] >> field[2] >> pull)) throw std::runtime_error("Missing field");
        const auto begin = std::chrono::steady_clock::now();
        // Each stage uses the same stable ID domain as the GPU. An OpenMP barrier
        // separates disjoint face phases. The lower cell owns both normal velocities.
        uint64_t attracted=0;
        #pragma omp parallel for schedule(static) reduction(+:attracted)
        for (int i=0; i<n; ++i) {
            const int p=pos[i], row=p/width;
            previous[i]=p;
            const std::array<int,3> xyz{p%width,row/depth,row%depth};
            Floats v=vel[i], d=travel[i], offset{}, a{0,-13,0};
            float r2=0;
            for (int k=0; k<3; ++k) {
                offset[k]=field[k]-(float(origin[k]+xyz[k])+.5f)*h-d[k];
                r2+=offset[k]*offset[k];
            }
            if (pull && r2<2.4f*2.4f) {
                ++attracted;
                const float response=std::clamp((1.f-r2/(2.4f*2.4f))*2.8f,0.f,1.f);
                const float damping=13.f*std::sqrt(response);
                for (int k=0;k<3;++k) a[k]+=offset[k]*(94.f*response)-v[k]*damping;
            }
            for (int k=0;k<3;++k) {
                v[k]=std::clamp(v[k]+a[k]*dt,-32.4f,32.4f);
                if (a[k]==0.f && std::abs(v[k])<.03f) v[k]=0;
                d[k]+=v[k]*dt;
            }
            vel[i]=v; travel[i]=d;
        }
        total[0]+=attracted;
        for (int k=0; k<3; ++k) for (int phase=0; phase<2; ++phase) {
            uint64_t contacts=0,moves=0,solid=0,edge=0;
            #pragma omp parallel for schedule(static) reduction(+:contacts,moves,solid,edge)
            for (int i=0; i<n; ++i) {
                const int p=pos[i];
                const int coord=k==0 ? p%width : (k==1 ? p/layer : p/width%depth);
                const int dir=((coord+origin[k])&1)==phase ? 1 : -1;
                const int q=p+dir*strides[k];
                const bool boundary=coord+dir<0 || coord+dir>=dims[k];
                const int other=boundary ? -1 : cell[q];
                if (other>0) {
                    if (dir<0) continue;
                    const int j=other-1;
                    const bool hits_a=travel[i][k]>=h, hits_b=travel[j][k]<=-h;
                    if (!hits_a && !hits_b) continue;
                    if (hits_a) travel[i][k]=0;
                    if (hits_b) travel[j][k]=0;
                    if (vel[i][k]>vel[j][k]) {
                        const float shared=(vel[i][k]+vel[j][k])*.5f;
                        vel[i][k]=vel[j][k]=shared;
                        ++contacts;
                    }
                } else if (travel[i][k]*dir>=h) {
                    if (other<0) {
                        travel[i][k]=0;
                        if (vel[i][k]*dir>0) vel[i][k]=0;
                        if (boundary) ++edge;
                        else ++solid;
                    } else {
                        cell[p]=0; cell[q]=i+1; pos[i]=q; travel[i][k]-=dir*h;
                        ++moves;
                    }
                }
            }
            total[1]+=contacts; total[2]+=moves; total[3]+=solid; total[4]+=edge;
        }
        log << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count() << '\n';
        if (t==0 || t+1==steps) {
            write(out/("position"+std::to_string(25+t)+".bin"),pos);
            write(out/("previous"+std::to_string(25+t)+".bin"),previous);
            write(out/("velocity"+std::to_string(25+t)+".bin"),vel);
            event_log << 25+t;
            for (auto value : total) event_log << ' ' << value;
            event_log << '\n';
        }
    }
} catch(const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
