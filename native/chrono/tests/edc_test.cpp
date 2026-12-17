// edc_test <model.blob> <geometry.json> <spec.json> [out.csv] - runs one manoeuvre and prints the summary.
// model.blob: the packed model as raw little-endian doubles (EastLapTests chrono-export writes it).
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "edchrono.h"

static std::string slurp(const char* p) { std::ifstream f(p, std::ios::binary); std::stringstream s; s << f.rdbuf(); return s.str(); }
static int prog(double f, void*) { static int last = -1; int p = (int)(f * 10); if (p != last) { last = p; std::fprintf(stderr, "."); } return 0; }

int main(int argc, char** argv) {
    if (argc < 4) { std::fprintf(stderr, "usage: edc_test model.blob geometry.json spec.json [out.csv] [--describe]\n"); return 2; }
    std::string b = slurp(argv[1]); std::vector<double> blob(b.size() / 8); std::memcpy(blob.data(), b.data(), blob.size() * 8);
    std::string geom = slurp(argv[2]), spec = slurp(argv[3]);
    char err[2048] = {0};
    std::printf("%s\n", edc_build_info());
    void* car = edc_car_create(blob.data(), (int)blob.size(), geom.c_str(), err, sizeof err);
    if (!car) { std::fprintf(stderr, "create failed: %s\n", err); return 1; }
    for (int i = 5; i < argc; i++) if (std::string(argv[i]) == "--describe") {
        std::vector<char> d(1 << 20); edc_car_describe(car, d.data(), (int)d.size()); std::printf("%s\n", d.data());
    }
    std::vector<char> sum(1 << 20); int need = 0;
    auto t0 = std::chrono::steady_clock::now();
    int rc = edc_run(car, spec.c_str(), argc > 4 ? argv[4] : nullptr, sum.data(), (int)sum.size(), &need, err, sizeof err, prog, nullptr);
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "\n");
    if (rc != 0) { std::fprintf(stderr, "run failed (%d): %s\n", rc, err); edc_car_free(car); return 1; }
    std::printf("%s\n", sum.data());
    std::fprintf(stderr, "wall time %.2f s\n", secs);
    edc_car_free(car);
    return 0;
}
