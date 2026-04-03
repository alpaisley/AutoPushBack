// AutoPushback.cpp
// X-Plane 12 FAT plugin – VR pushback
//
// Uses override_planepath + direct local_x/z positioning and true_psi
// heading write – the only reliable way to turn an aircraft from a plugin.
//
// Idle menu:   Start
// Active menu: Left | Right | Stop
//
// Build:  cmake -S . -B build -A x64
//         cmake --build build --config Release

#define NOMINMAX
#define _USE_MATH_DEFINES
#include <cmath>

#include "XPLMPlugin.h"
#include "XPLMMenus.h"
#include "XPLMDataAccess.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

#include <cstring>
#include <string>
#include <algorithm>
#include <fstream>

// ─────────────────────────────────────────────────────────────────────────────
//  Config – loaded from AutoPushback.ini, falls back to defaults
// ─────────────────────────────────────────────────────────────────────────────

static float  CFG_SPEED_MPS     = 1.5f;   // pushback speed (~3 kt)
static float  CFG_TURN_RADIUS_M = 35.0f;  // tug steering radius (wider = gentler)
static float  CFG_MAIN_GEAR_M   = 20.0f;  // nose ref → main gear distance
static float  CFG_START_DELAY_S = 2.0f;   // pause before moving

static constexpr double DEG2RAD = M_PI / 180.0;

// Simple ini parser – reads "key = value" lines, ignores # comments
static void loadConfig()
{
    char sysPath[1024] = {};
    XPLMGetSystemPath(sysPath);
    std::string iniPath = std::string(sysPath) +
                          "Resources/plugins/AutoPushback/AutoPushback.ini";

    std::ifstream f(iniPath);
    if (!f.is_open()) {
        XPLMDebugString(("AutoPushback: config not found at " + iniPath +
                         " – using defaults\n").c_str());
        return;
    }

    std::string line;
    while (std::getline(f, line)) {
        // Strip comments
        auto hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);

        auto eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = line.substr(0, eq);
        std::string val = line.substr(eq + 1);

        // Trim whitespace
        auto trim = [](std::string &s) {
            size_t a = s.find_first_not_of(" \t\r\n");
            size_t b = s.find_last_not_of(" \t\r\n");
            s = (a == std::string::npos) ? "" : s.substr(a, b - a + 1);
        };
        trim(key); trim(val);
        if (key.empty() || val.empty()) continue;

        float v = std::stof(val);
        if      (key == "speed_mps")     CFG_SPEED_MPS     = v;
        else if (key == "turn_radius_m") CFG_TURN_RADIUS_M = v;
        else if (key == "main_gear_m")   CFG_MAIN_GEAR_M   = v;
        else if (key == "start_delay_s") CFG_START_DELAY_S = v;
    }

    XPLMDebugString(("AutoPushback: config loaded – speed=" +
                     std::to_string(CFG_SPEED_MPS) +
                     " radius=" + std::to_string(CFG_TURN_RADIUS_M) +
                     " gear="   + std::to_string(CFG_MAIN_GEAR_M) +
                     " delay="  + std::to_string(CFG_START_DELAY_S) + "\n").c_str());
}

// ─────────────────────────────────────────────────────────────────────────────
//  State
// ─────────────────────────────────────────────────────────────────────────────

enum class Phase { IDLE, DELAY, STRAIGHT, TURNING };

static Phase  g_phase      = Phase::IDLE;
static float  g_delayTimer = 0.0f;
static float  g_turnTarget = 0.0f;
static float  g_turnSign   = 0.0f;
static float  g_curHdg     = 0.0f;
static double g_arcCX      = 0.0;
static double g_arcCZ      = 0.0;   // our driven heading (not read from psi)

// ─────────────────────────────────────────────────────────────────────────────
//  Globals
// ─────────────────────────────────────────────────────────────────────────────

static XPLMMenuID       g_menu    = nullptr;
static int              g_menuIdx = -1;
static XPLMFlightLoopID g_loop    = nullptr;

static XPLMCommandRef g_cmdStart = nullptr;
static XPLMCommandRef g_cmdLeft  = nullptr;
static XPLMCommandRef g_cmdRight = nullptr;
static XPLMCommandRef g_cmdStop  = nullptr;

// Position datarefs (double – OpenGL local coords)
static XPLMDataRef g_drX      = nullptr;
static XPLMDataRef g_drY      = nullptr;
static XPLMDataRef g_drZ      = nullptr;
// Heading – true_psi is writable when override is active
static XPLMDataRef g_drPsi    = nullptr;
// Velocity – zero these on halt so physics settle cleanly
static XPLMDataRef g_drVx     = nullptr;
static XPLMDataRef g_drVy     = nullptr;
static XPLMDataRef g_drVz     = nullptr;
// Override array [0] = 1 to take control of planepath
static XPLMDataRef g_drOvr    = nullptr;
// Parking brake
static XPLMDataRef g_drBrake  = nullptr;
// Nosewheel steer angle – float array, index 0, degrees
static XPLMDataRef g_drSteer  = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
//  Helpers
// ─────────────────────────────────────────────────────────────────────────────

static float shortAngle(float from, float to)
{
    return fmod(to - from + 540.0f, 360.0f) - 180.0f;
}

static void setNoseSteer(float deg)
{
    // sim/flightmodel2/gear/tire_steer_actual_deg is a float array
    // index 0 = nose gear, positive = right
    if (g_drSteer) XPLMSetDatavf(g_drSteer, &deg, 0, 1);
}

static void setOverride(bool on)
{
    if (!g_drOvr) return;
    int v = on ? 1 : 0;
    XPLMSetDatavi(g_drOvr, &v, 0, 1);
}

// Move aircraft by (dx, dz) in OpenGL local space and set heading
static void moveAircraft(double dx, double dz, float hdg)
{
    double x = XPLMGetDatad(g_drX) + dx;
    double y = XPLMGetDatad(g_drY);
    double z = XPLMGetDatad(g_drZ) + dz;
    XPLMSetDatad(g_drX, x);
    XPLMSetDatad(g_drY, y);
    XPLMSetDatad(g_drZ, z);
    XPLMSetDataf(g_drPsi, hdg);
    // zero velocity so flight model doesn't fight us
    XPLMSetDataf(g_drVx, 0.0f);
    XPLMSetDataf(g_drVy, 0.0f);
    XPLMSetDataf(g_drVz, 0.0f);
}

static void halt()
{
    XPLMSetDataf(g_drVx, 0.0f);
    XPLMSetDataf(g_drVy, 0.0f);
    XPLMSetDataf(g_drVz, 0.0f);
    setNoseSteer(0.0f);
    setOverride(false);
    if (g_drBrake) XPLMSetDataf(g_drBrake, 1.0f);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Menu
// ─────────────────────────────────────────────────────────────────────────────

static void buildIdleMenu()
{
    XPLMClearAllMenuItems(g_menu);
    XPLMAppendMenuItem(g_menu, "Start", (void*)0, 1);
}

static void buildActiveMenu()
{
    XPLMClearAllMenuItems(g_menu);
    XPLMAppendMenuItem(g_menu, "Nose Left",  (void*)1, 1);
    XPLMAppendMenuItem(g_menu, "Nose Right", (void*)2, 1);
    XPLMAppendMenuSeparator(g_menu);
    XPLMAppendMenuItem(g_menu, "Stop",  (void*)3, 1);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Control
// ─────────────────────────────────────────────────────────────────────────────

static void doStart()
{
    if (g_phase != Phase::IDLE) return;

    if (g_drBrake && XPLMGetDataf(g_drBrake) > 0.5f)
        XPLMSpeakString("Release parking brake");

    // Snapshot current heading as our driven heading
    g_curHdg     = XPLMGetDataf(g_drPsi);
    g_phase      = Phase::DELAY;
    g_delayTimer = CFG_START_DELAY_S;

    buildActiveMenu();
    XPLMSpeakString("Pushback starting");
}

static void doTurn(float sign)
{
    if (g_phase != Phase::STRAIGHT) return;

    // Find the rear axle position (behind the aircraft origin)
    double tailBrg = fmod(g_curHdg + 180.0, 360.0) * DEG2RAD;
    double rearX   = XPLMGetDatad(g_drX) + sin(tailBrg) * CFG_MAIN_GEAR_M;
    double rearZ   = XPLMGetDatad(g_drZ) - cos(tailBrg) * CFG_MAIN_GEAR_M;

    // Arc centre is perpendicular to the aircraft at the rear axle,
    // offset to the turn side by CFG_TURN_RADIUS_M.
    // Right of tail direction = hdg - 90, left = hdg + 90
    float sideBrg  = fmod(g_curHdg - sign * 90.0f + 360.0f, 360.0f);
    double sBrgRad = sideBrg * DEG2RAD;
    g_arcCX = rearX + sin(sBrgRad) * CFG_TURN_RADIUS_M;
    g_arcCZ = rearZ - cos(sBrgRad) * CFG_TURN_RADIUS_M;

    g_turnSign   = sign;
    g_turnTarget = fmod(g_curHdg + sign * 90.0f + 360.0f, 360.0f);
    g_phase      = Phase::TURNING;

    XPLMDebugString(("AutoPushback: turn sign=" + std::to_string(sign) +
                     " hdg=" + std::to_string(g_curHdg) +
                     " target=" + std::to_string(g_turnTarget) +
                     " radius=" + std::to_string(CFG_TURN_RADIUS_M) + "\n").c_str());

    XPLMSpeakString(sign > 0.0f ? "Turning right" : "Turning left");
}

static void doStop()
{
    if (g_phase == Phase::IDLE) return;
    halt();
    g_phase = Phase::IDLE;
    buildIdleMenu();
    XPLMSpeakString("Pushback complete, parking brake set");
}

// ─────────────────────────────────────────────────────────────────────────────
//  Flight loop
// ─────────────────────────────────────────────────────────────────────────────

static float loopCB(float dt, float, int, void*)
{
    switch (g_phase) {

    case Phase::IDLE:
        return -1.0f;

    case Phase::DELAY:
        g_delayTimer -= dt;
        if (g_delayTimer > 0.0f) return -1.0f;
        if (g_drBrake) XPLMSetDataf(g_drBrake, 0.0f);
        setOverride(true);
        g_phase = Phase::STRAIGHT;
        return -1.0f;

    case Phase::STRAIGHT: {
        setNoseSteer(0.0f);
        // Move directly backwards along g_curHdg
        double moveBrg = fmod(g_curHdg + 180.0, 360.0) * DEG2RAD;
        double dist    = CFG_SPEED_MPS * dt;
        moveAircraft(sin(moveBrg) * dist, -cos(moveBrg) * dist, g_curHdg);
        return -1.0f;
    }

    case Phase::TURNING: {
        float turnRateDeg = CFG_SPEED_MPS / CFG_TURN_RADIUS_M * (float)(180.0 / M_PI);
        float dHdgDeg     = g_turnSign * turnRateDeg * dt;

        float err = shortAngle(g_curHdg, g_turnTarget);
        if (g_turnSign > 0.0f && dHdgDeg >  err) dHdgDeg =  err;
        if (g_turnSign < 0.0f && dHdgDeg <  err) dHdgDeg =  err;

        // ── Nose wheel position (what the tug is pushing) ──
        // Nose wheel is at aircraft origin (local_x/z represents nose ref)
        double noseX = XPLMGetDatad(g_drX);
        double noseZ = XPLMGetDatad(g_drZ);

        // Move nose wheel straight back at full speed
        double noseTailBrg = fmod(g_curHdg + 180.0, 360.0) * DEG2RAD;
        double dist        = CFG_SPEED_MPS * dt;
        noseX += sin(noseTailBrg) * dist;
        noseZ -= cos(noseTailBrg) * dist;

        // Apply heading rotation — nose wheel arc curves to the turn side
        g_curHdg = fmod(g_curHdg + dHdgDeg + 360.0f, 360.0f);

        // ── Main gear follows — it's CFG_MAIN_GEAR_M behind the nose ──
        // It cannot move sideways (tyres resist), so we just place it
        // behind the nose along the new heading
        double noseBrg = g_curHdg * DEG2RAD;
        double mainX   = noseX - sin(noseBrg) * CFG_MAIN_GEAR_M;
        double mainZ   = noseZ + cos(noseBrg) * CFG_MAIN_GEAR_M;

        // Aircraft origin = nose position (same as noseX/noseZ)
        XPLMSetDatad(g_drX, noseX);
        XPLMSetDatad(g_drZ, noseZ);
        XPLMSetDataf(g_drPsi, g_curHdg);
        XPLMSetDataf(g_drVx, 0.0f);
        XPLMSetDataf(g_drVy, 0.0f);
        XPLMSetDataf(g_drVz, 0.0f);

        // During pushback the nosewheel steers opposite to turn direction
        float steerDeg = -g_turnSign * (float)(atan2(CFG_MAIN_GEAR_M, CFG_TURN_RADIUS_M) * 180.0 / M_PI);
        setNoseSteer(steerDeg);

        (void)mainX; (void)mainZ; // available for debug if needed

        if (fabsf(shortAngle(g_curHdg, g_turnTarget)) < 0.5f) {
            halt();
            g_phase = Phase::IDLE;
            buildIdleMenu();
            XPLMSpeakString("Pushback complete, parking brake set");
        }
        return -1.0f;
    }

    default: return -1.0f;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Commands + menu
// ─────────────────────────────────────────────────────────────────────────────

static int cmdStart(XPLMCommandRef, XPLMCommandPhase p, void*)
{ if (p == xplm_CommandBegin) doStart();      return 0; }

static int cmdLeft(XPLMCommandRef, XPLMCommandPhase p, void*)
{ if (p == xplm_CommandBegin) doTurn(-1.0f);  return 0; }

static int cmdRight(XPLMCommandRef, XPLMCommandPhase p, void*)
{ if (p == xplm_CommandBegin) doTurn(+1.0f);  return 0; }

static int cmdStop(XPLMCommandRef, XPLMCommandPhase p, void*)
{ if (p == xplm_CommandBegin) doStop();       return 0; }

static void menuHandler(void*, void *ref)
{
    switch ((intptr_t)ref) {
        case 0: doStart();     break;
        case 1: doTurn(-1.0f); break;
        case 2: doTurn(+1.0f); break;
        case 3: doStop();      break;
        default: break;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Plugin lifecycle
// ─────────────────────────────────────────────────────────────────────────────

PLUGIN_API int XPluginStart(char *outName, char *outSig, char *outDesc)
{
    strcpy(outName, "AutoPushback");
    strcpy(outSig,  "uk.co.alpaisley.autopushback");
    strcpy(outDesc, "VR pushback – start / left / right / stop");

    loadConfig();

    g_drX     = XPLMFindDataRef("sim/flightmodel/position/local_x");
    g_drY     = XPLMFindDataRef("sim/flightmodel/position/local_y");
    g_drZ     = XPLMFindDataRef("sim/flightmodel/position/local_z");
    g_drPsi   = XPLMFindDataRef("sim/flightmodel/position/psi");
    g_drVx    = XPLMFindDataRef("sim/flightmodel/position/local_vx");
    g_drVy    = XPLMFindDataRef("sim/flightmodel/position/local_vy");
    g_drVz    = XPLMFindDataRef("sim/flightmodel/position/local_vz");
    g_drOvr   = XPLMFindDataRef("sim/operation/override/override_planepath");
    g_drBrake = XPLMFindDataRef("sim/flightmodel/controls/parkbrake");
    g_drSteer = XPLMFindDataRef("sim/flightmodel2/gear/tire_steer_actual_deg");

    if (!g_drOvr)
        XPLMDebugString("AutoPushback: WARNING – override_planepath not found\n");
    if (!g_drSteer)
        XPLMDebugString("AutoPushback: WARNING – tire_steer_actual_deg not found\n");

    g_cmdStart = XPLMCreateCommand("alpaisley/autopushback/start", "AutoPushback: start");
    g_cmdLeft  = XPLMCreateCommand("alpaisley/autopushback/left",  "AutoPushback: nose left");
    g_cmdRight = XPLMCreateCommand("alpaisley/autopushback/right", "AutoPushback: nose right");
    g_cmdStop  = XPLMCreateCommand("alpaisley/autopushback/stop",  "AutoPushback: stop");

    XPLMRegisterCommandHandler(g_cmdStart, cmdStart, 1, nullptr);
    XPLMRegisterCommandHandler(g_cmdLeft,  cmdLeft,  1, nullptr);
    XPLMRegisterCommandHandler(g_cmdRight, cmdRight, 1, nullptr);
    XPLMRegisterCommandHandler(g_cmdStop,  cmdStop,  1, nullptr);

    g_menuIdx = XPLMAppendMenuItem(XPLMFindPluginsMenu(), "AutoPushback", nullptr, 1);
    g_menu    = XPLMCreateMenu("AutoPushback", XPLMFindPluginsMenu(),
                                g_menuIdx, menuHandler, nullptr);
    buildIdleMenu();

    XPLMCreateFlightLoop_t fl = {};
    fl.structSize   = sizeof(fl);
    fl.phase        = xplm_FlightLoop_Phase_BeforeFlightModel;
    fl.callbackFunc = loopCB;
    g_loop = XPLMCreateFlightLoop(&fl);
    XPLMScheduleFlightLoop(g_loop, -1.0f, 1);

    return 1;
}

PLUGIN_API void XPluginStop()
{
    if (g_loop) { XPLMDestroyFlightLoop(g_loop); g_loop = nullptr; }
    if (g_menu) { XPLMDestroyMenu(g_menu);        g_menu = nullptr; }
    XPLMUnregisterCommandHandler(g_cmdStart, cmdStart, 1, nullptr);
    XPLMUnregisterCommandHandler(g_cmdLeft,  cmdLeft,  1, nullptr);
    XPLMUnregisterCommandHandler(g_cmdRight, cmdRight, 1, nullptr);
    XPLMUnregisterCommandHandler(g_cmdStop,  cmdStop,  1, nullptr);
}

PLUGIN_API int  XPluginEnable()  { return 1; }
PLUGIN_API void XPluginDisable() { halt(); g_phase = Phase::IDLE; }

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, int, void*) {}