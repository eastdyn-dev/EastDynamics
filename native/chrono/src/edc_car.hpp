// EastDynamics multibody engine - the car in Project Chrono.
//
//  * EdSuspension (ChGenericWheeledSuspension): per side an upright, the wishbones (two-force legs when nothing else is
//    mounted on them, a rigid A-arm body on a revolute pivot when the push / pull rod is), the toe link, the rod, and a
//    rocker on its pivot axis; the heave and roll elements run rocker to rocker, coil-overs rocker to chassis.
//  * EdSteering (ChSteering): the rack on a prismatic joint, driven through the column compliance (or rigidly).
//  * EdTyre (ChForceElementTire): EastDynamics' PAC2002 (ed::Tyre, the same code as the 15-DOF model) on a disc in
//    contact with the 3-D road (single point, four points or the envelope over the contact patch).
//  * EdTerrain (ChTerrain): flat road with kerbs, ISO 8608 roughness, K&C rig pads, a height grid and grip patches.
//  * EdCar: the system, the vehicle, the powertrain / brake / TC / ABS / LSD logic of the 15-DOF model, aero, stops,
//    anti-roll bar, and the recorder.
#pragma once
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/chassis/ChRigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/ChSteering.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChGenericWheeledSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.h"

#include "drive.hpp"  // ed::Model, ed::Tyre, ed::Track, ed::Driver (EastDynamics C++ core)

namespace edc {

using namespace chrono;
using namespace chrono::vehicle;

// ------------------------------------------------------------------ geometry (from the JSON, metres)
struct CornerGeom {
    // hardpoints (DaveLap3D frame: x forward from the rear axle line, y left, z up from the ground), metres
    ChVector3d contact, wheelc, brg_o, brg_i, uwb_f, uwb_r, uwb_o, lwb_f, lwb_r, lwb_o, toe_i, toe_o, rod_w, rod_r, rk_f, rk_r, heave, roll, spr_r, spr_c;
    bool hasRod = false, hasRocker = false, hasHeave = false, hasRoll = false, hasSprR = false, hasSprC = false;
    // part masses (kg) and their reference points (m): hub, rotor, cal, motor, uwb, lwb, toe, rod, upright, rocker
    std::map<std::string, std::pair<double, ChVector3d>> parts;
    // the parts' own inertia about their centres of mass along the vehicle axes (kg m^2), when given ("inertia": [ixx, iyy, izz])
    std::map<std::string, ChVector3d> partInertia;
    double mass(const std::string& k) const { auto it = parts.find(k); return it == parts.end() ? 0 : it->second.first; }
    ChVector3d inertia(const std::string& k) const { auto it = partInertia.find(k); return it == partInertia.end() || mass(k) <= 0 ? ChVector3d(0, 0, 0) : it->second; }
    ChVector3d at(const std::string& k, const ChVector3d& dflt) const { auto it = parts.find(k); return it == parts.end() || it->second.first <= 0 ? dflt : it->second.second; }
};

struct AxleGeom {
    std::string name;      // "front" / "rear"
    bool steered = false;  // toe links on the rack
    int rodOn = 0;         // 0 upper wishbone, 1 lower wishbone, 2 upright
    bool pullrod = false;
    bool cornerSprings = false;  // coil-overs rocker -> chassis (else heave / roll elements rocker -> rocker)
    CornerGeom c[2];             // 0 left, 1 right
};

struct Compliance {
    // N/mm, 0 = rigid joint
    double pickupRadial = 0, pickupAxial = 0, ballJoint = 0, toeLink = 0, rod = 0, rockerPivot = 0, rackMount = 0;
    double dampingRatio = 0.02;  // bushing damping as a fraction of stiffness (s), for numerical calm
    bool any() const { return pickupRadial > 0 || pickupAxial > 0 || ballJoint > 0 || toeLink > 0 || rod > 0 || rockerPivot > 0 || rackMount > 0; }
};

struct Geometry {
    AxleGeom ax[2];  // 0 front, 1 rear
    double chassisMass = 0; ChVector3d chassisCom; ChVector3d chassisInertia;  // about its COM, chassis frame
    double rackMass = 0.5, pinionMass = 0;  // rack (real mass) and the pinion inertia reflected to the rack (kg, along it only)
    Compliance comp;
    double tyreWidth = 0.19;
    double wheelInertia = 0;  // the wheel's own spin inertia (kg m^2); the rest of the 15-DOF Iw (motor rotor x ratio^2) goes on the axle shaft
    double dt = 5e-4;
    int collision = 2;  // 0 single point, 1 four points, 2 envelope
    double kappaRelax = 0;  // longitudinal slip relaxation length (m), 0 = algebraic as in the 15-DOF model
    std::string solver = "sparse_lu";
    bool torsion = false; double torsionK = 0;  // chassis torsional stiffness (N m / deg), reserved
};

bool parseGeometry(const std::string& json, Geometry& g, std::string& err);

// ------------------------------------------------------------------ terrain
struct Kerb {
    // a strip in the world frame: start (x0, y0), direction psi, length along it, lateral band [n0, n1] (left of the
    // direction positive), profile: 0 trapezoid (height h, ramp length r), 1 sawtooth ribs (height h, pitch p),
    // 2 sine bumps (height h, wavelength p), 3 step (height h)
    double x0 = 0, y0 = 0, psi = 0, length = 1, n0 = -1, n1 = 1, h = 0.03, ramp = 0.1, pitch = 0.25; int profile = 0;
    double height(double x, double y) const;
};

struct GripPatch { double x0, y0, x1, y1, factor; };

class EdTerrain : public ChTerrain {
  public:
    // ISO 8608 roughness along world x (straight runs) or along the arc of a circle (constant radius)
    std::vector<double> zl, zr; double rdx = 0.02, rlen = 0, rhalf = 0.6; int rmode = 0;  // 0 none, 1 along x, 2 circle
    double cx = 0, cy = 0, cR = 0;   // circle centre and radius for rmode 2
    std::vector<Kerb> kerbs;
    std::vector<GripPatch> grip;
    // K&C rig pads: z of the pad under each wheel (x, y centre, radius)
    bool pads = false; std::array<ChVector3d, 4> padAt; std::array<double, 4> padZ{}; double padR = 0.35;
    // floating pads (K&C rig): the pads carry only the vertical load; the rig's loads are applied at the contact patches
    bool padsFloat = false;
    // height grid (bilinear) over [gx0, gx0 + (gnx-1) gdx] x [gy0, ...]
    std::vector<double> grid; int gnx = 0, gny = 0; double gx0 = 0, gy0 = 0, gdx = 1, gdy = 1;
    double baseGrip = 1;

    double GetHeight(const ChVector3d& loc) const override;
    ChVector3d GetNormal(const ChVector3d& loc) const override;
    float GetCoefficientFriction(const ChVector3d& loc) const override;
    double GripAt(double x, double y) const;

    void makeIsoRoad(int roadClass, double gd, double length, int seed, double halfTrack, bool circle);
  private:
    double roughAt(double x, double y) const;
};

// ------------------------------------------------------------------ tyre
class EdTyre : public ChForceElementTire {
  public:
    EdTyre(const std::string& name, const ed::Model& m, int corner, const Geometry& g);
    std::string GetTemplateName() const override { return "EdPac2002"; }
    double GetRadius() const override { return R0; }
    double GetWidth() const override { return width; }
    double GetTireMass() const override { return 0; }
    ChVector3d GetTireInertia() const override { return ChVector3d(0, 0, 0); }
    double GetVisualizationWidth() const override { return width; }
    double GetDeflection() const override { return m_data.depth; }
    void Synchronize(double time, const ChTerrain& terrain) override;
    void Advance(double step) override;
    void Initialize(std::shared_ptr<ChWheel> wheel) override;

    // state, for the car's controller and the recorder
    double Fz = 0, Fx = 0, Fy = 0, Mz = 0, kappa = 0, alpha = 0, alphaSS = 0, camber = 0, Re = 0, omega = 0, vx = 0, vy = 0, grip = 1;
    bool contact = false;
    ChVector3d cpos;  // contact point (world)
    const int corner; const bool left;

  protected:
    double GetNormalStiffnessForce(double depth) const override { return Kt * depth; }
    double GetNormalDampingForce(double depth, double vel) const override { return Ct * vel; }

  private:
    const ed::Model& M;
    double R0, Kt, Ct, width, kappaState = 0, kappaSS = 0, sigmaK;
    ChFunctionInterp area2depth;
};

// ------------------------------------------------------------------ wheel, chassis, steering, suspension
class EdWheel : public ChWheel {
  public:
    EdWheel(const std::string& name, double radius, double width) : ChWheel(name), r(radius), w(width) {}
    double GetWheelMass() const override { return 0; }
    const ChVector3d& GetWheelInertia() const override { static ChVector3d z(0, 0, 0); return z; }
    double GetRadius() const override { return r; }
    double GetWidth() const override { return w; }
  private:
    double r, w;
};

class EdChassis : public ChRigidChassis {
  public:
    EdChassis(const std::string& name, double mass, const ChVector3d& com, const ChVector3d& inertia, bool fixed)
        : ChRigidChassis(name, fixed), m(mass), c(com) { I.setZero(); I(0, 0) = inertia.x(); I(1, 1) = inertia.y(); I(2, 2) = inertia.z(); }
    ChCoordsys<> GetLocalDriverCoordsys() const override { return ChCoordsys<>(c + ChVector3d(0, 0, 0.3), QUNIT); }
  protected:
    double GetBodyMass() const override { return m; }
    ChMatrix33<> GetBodyInertia() const override { return I; }
    ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(c, QUNIT); }
  private:
    double m; ChVector3d c; ChMatrix33<> I;
};

class EdSteering : public ChSteering {
  public:
    EdSteering(const std::string& name, const ed::Model& m, const AxleGeom& ax, double linkMass, double pinionMass, double mountK);
    std::string GetTemplateName() const override { return "EdRack"; }
    void Synchronize(double time, const DriverInputs& in) override;
    void InitializeInertiaProperties() override;
    void UpdateInertiaProperties() override;
    // rack command (mm of rack, the steering wheel angle times the rack gain) and its rate (mm/s)
    double cmd = 0, cmdRate = 0;
    double RackMm() const;       // rack travel (mm, + = toward +y)
    double RackForce() const;    // the tyres' force on the rack (N, + pushes it toward +y), held by the column
    double SteeringTorque() const { return -RackForce() * M.RackRp; }
  protected:
    void Construct(std::shared_ptr<ChChassis> chassis, const ChVector3d& location, const ChQuaternion<>& rotation) override;
  private:
    const ed::Model& M; ChVector3d linkPos; double linkMass, pinionMass, mountK;
    unsigned int accIdx = 0;
    std::shared_ptr<ChLinkLockPrismatic> prismatic;
    std::shared_ptr<ChLinkTSDA> column;   // compliant rack (RackDof)
    std::shared_ptr<ChLinkLockLinActuator> actuator;  // rigid rack
    std::shared_ptr<ChBody> chassisBody;
    double lastForce = 0;
    friend class ColumnForce;
  public:
    const ed::Model& Model() const { return M; }
};

class EdSuspension : public ChGenericWheeledSuspension {
  public:
    EdSuspension(const std::string& name, const ed::Model& m, int axle, const AxleGeom& ax, const Compliance& comp, double wheelInertia);
    // element force functor needs the axle and element (0 heave / left coil-over, 1 roll / right coil-over)
    const AxleGeom& G;
    int axle;
    std::vector<std::string> legs[2];   // names of distance constraints that are wishbone legs, per side
    bool armBody[2][2] = {};            // [upper/lower][side] wishbone modelled as a body (rod mounted on it)
    std::vector<std::string> notes;     // modelling notes (e.g. compliance not applied)
    bool IsSteerable() const override { return G.steered; }
    bool IsIndependent() const override { return true; }
  protected:
    double getSpindleRadius() const override { return 0.06; }
    double getSpindleWidth() const override { return 0.04; }
    double getCamberAngle() const override { return camber; }
    double getToeAngle() const override { return toe; }
    ChVector3d getSpindlePos() const override { return G.c[0].wheelc; }
    double getSpindleMass() const override { return spMass; }
    const ChVector3d& getSpindleInertia() const override { return spInertia; }
    BodyIdentifier getSpindleAttachmentBody() const override { return BodyIdentifier("upright"); }
    double getAxleInertia() const override { return axleInertia; }
    BodyIdentifier getAntirollBody() const override { return BodyIdentifier("upright"); }
  private:
    double camber = 0, toe = 0, spMass = 1, axleInertia = 1e-4; ChVector3d spInertia;
};

class EdVehicle : public ChWheeledVehicle {
  public:
    EdVehicle(ChSystem* sys, const std::string& name) : ChWheeledVehicle(name, sys) {}
    void SetParts(std::shared_ptr<ChChassis> ch, std::vector<std::shared_ptr<ChAxle>> axles, std::shared_ptr<ChSteering> st) {
        m_chassis = ch; m_axles = axles; m_steerings.clear(); if (st) m_steerings.push_back(st);
    }
    unsigned int GetNumberAxles() const override { return 2; }
    double GetWheelbase() const override { return wb; }
    double GetMinTurningRadius() const override { return 3; }
    double GetMaxSteeringAngle() const override { return 0.5; }
    void Initialize(const ChCoordsys<>& chassisPos, double chassisFwdVel = 0) override;
    double wb = 1.53; int steeredAxle = 0;
    std::vector<ChVector3d> axleLoc;
};

// ------------------------------------------------------------------ recorder
struct Recorder {
    std::vector<std::string> names, units; std::map<std::string, int> idx;
    std::vector<std::vector<double>> cols;
    void add(const std::string& k, double v, const char* unit);
    size_t rows() const { return cols.empty() ? 0 : cols[0].size(); }
    const std::vector<double>* col(const std::string& k) const { auto it = idx.find(k); return it == idx.end() ? nullptr : &cols[it->second]; }
    bool writeCsv(const std::string& path, std::string& err) const;
};

// ------------------------------------------------------------------ the car
struct LinkLoads {
    // per corner: axial forces (N, + tension) of the wishbone legs (upper front, upper rear, lower front, lower rear),
    // toe link, rod; ball joint forces (upper, lower, magnitude) and rocker pivot reaction (magnitude)
    double uf = 0, ur = 0, lf = 0, lr = 0, toe = 0, rod = 0, ubj = 0, lbj = 0, rocker = 0;
};

class EdCar {
  public:
    EdCar(const ed::Model& model, const Geometry& g);
    ~EdCar();
    // builds a fresh system with the car at the pose (x, y on the ground, heading psi) and forward speed;
    // fixedChassis = K&C rig (chassis held at its design pose)
    void Build(double x, double y, double psi, double speed, bool fixedChassis);
    void Step(double dt);
    double Time() const;

    // controls (the 15-DOF model's): rack command (mm) and rate (mm/s), throttle and brake 0..1
    ed_controls ctl{};
    // extra per-wheel torque (N m, e.g. a locked wheel in the rig) and external forces at the contact patches (world)
    std::array<double, 4> extraTorque{}; std::array<ChVector3d, 4> rigForce{}; std::array<double, 4> rigMz{};
    bool brakesLocked = false;  // K&C: wheels held against rotation (a zero-speed motor between spindle and upright)
    void LockWheels(bool on);
    void LockFrame(int i, const std::shared_ptr<ChLinkMateGeneric>& lk);
    std::array<double, 4> extraDrive{};  // rig: drive torque at the wheel (N m) through the powertrain's reaction path
    double gripScale = 1;       // track grip on top of the tyre model
    double windX = 0, windY = 0;

    // state
    std::shared_ptr<ChBody> Upright(int i) const { return uprights[i]; }
    void ChassisState(double& X, double& Y, double& psi, double& u, double& v, double& r) const;
    ChVector3d LocalAccel() const;  // m/s^2, chassis frame, at the chassis COM
    double Roll() const, Pitch() const, Heave() const;  // rad, rad, m (COM height change)
    double Travel(int i) const;       // wheel centre vertical travel relative to the chassis (m, + bump)
    double TravelRate(int i) const;   // m/s
    double WheelSteer(int i) const;   // rad, heading of the wheel relative to the chassis x axis (+ left)
    double WheelCamberBody(int i) const;  // rad, camber relative to the chassis (negative = top in)
    double ElementLength(int a, int e) const;  // m
    double ElementVelocity(int a, int e) const;
    double ElementForce(int a, int e) const;   // N, + compression
    double DamperForce(int a, int e) const;
    double RideHeightChange(bool front) const; // m
    LinkLoads Loads(int i) const;
    void Record(Recorder& rec, double s = std::nan(""), double n = std::nan(""));
    void Describe(std::string& out) const;

    // the 15-DOF style state for the path-following driver (X, Y, Psi, U, V, R, wheel speeds)
    void DriverState(double* x) const;

    const ed::Model& M; Geometry G;
    std::unique_ptr<ChSystemNSC> sys;
    std::shared_ptr<EdVehicle> veh;
    std::shared_ptr<EdSteering> steering;
    std::shared_ptr<EdSuspension> susp[2];
    std::shared_ptr<EdTyre> tyre[4];
    std::shared_ptr<EdTerrain> terrain;
    double aeroDown = 0, aeroDrag = 0, aeroFrontRH = 0, aeroRearRH = 0; ed::AeroCoeffs aeroC;
    double powerMech = 0, energy = 0;
    std::array<double, 4> driveT{}, brakeT{};
    std::array<ChVector3d, 4> wc0;   // design wheel centres (chassis frame)
    std::array<double, 4> stopForce{}, arbForce{};
    std::array<std::shared_ptr<ChBody>, 4> uprights;
    std::array<std::shared_ptr<ChLinkMateGeneric>, 4> locks;
    double frontAxleX = 0, rearAxleX = 0, copZ = 0, comZ0 = 0;

  private:
    void ApplyTorques();
    void ApplyCornerForces();
    std::shared_ptr<ChLinkTSDA> Element(int a, int e) const;
    std::vector<unsigned int> acc;  // accumulators: chassis, then spindles 0..3
    std::map<std::string, std::shared_ptr<ChLinkBase>> links;
    void IndexLinks();
    std::shared_ptr<ChLinkBase> Link(const std::string& name) const;
};

}  // namespace edc
