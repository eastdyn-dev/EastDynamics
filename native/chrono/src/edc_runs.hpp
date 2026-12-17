// EastDynamics multibody engine - manoeuvres.
#pragma once
#include <map>
#include <string>
#include <vector>

#include "edc_car.hpp"
#include "chrono_thirdparty/rapidjson/document.h"
#include "../include/edchrono.h"

namespace edc {

struct Summary {
    std::map<std::string, double> nums;
    std::map<std::string, std::vector<double>> arrays;
    std::map<std::string, std::string> strs;
    std::string str() const;
};

class Runner {
  public:
    explicit Runner(EdCar& c) : car(c) {}
    int Run(const std::string& specJson, Summary& out, std::string& err);
    Recorder rec;
    edc_progress_fn progress = nullptr; void* user = nullptr;
    edc_sample_fn sample = nullptr;   // live rows (ABI 2)

  private:
    EdCar& car; double lastProgress = -1; bool stop = false; std::string liveNames; size_t liveCols = 0; std::vector<double> liveRow;
    void SetupTerrain(const rapidjson::Value& spec);
    void UsePads();
    bool Tick(double frac);
    void Sample(double s = std::nan(""), double n = std::nan(""));
    double Dt(const rapidjson::Value& spec) const;
    int Every(const rapidjson::Value& spec, double dt) const;
    static int RoadClass(const rapidjson::Value& r);
    int Settle(const rapidjson::Value& spec, Summary& out);
    int KandC(const rapidjson::Value& spec, Summary& out);
    int SteerTest(const rapidjson::Value& spec, Summary& out, int kind);
    int ConstantRadius(const rapidjson::Value& spec, Summary& out);
    int Straight(const rapidjson::Value& spec, Summary& out, int kind);
    int Lap(const rapidjson::Value& spec, Summary& out);
    int Follow(const rapidjson::Value& spec, Summary& out, const ed::Track& track, std::vector<double> vref, std::vector<double> aref,
               double sStart, double vStart, double maxTime, bool timeLap, double sEnd);
};

}  // namespace edc
