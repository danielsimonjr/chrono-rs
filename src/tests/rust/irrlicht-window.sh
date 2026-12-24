#!/usr/bin/env bash
# Usage: bash irrlicht-window.sh BUILD OUT
# Linux, Irrlicht 1.8, X11 development files and Xvfb. Renders the paths
# linkage and a marker pass on the same device. Reads actual X11 pixels.
# cpp.csv: action (0 tick, negative keydown, positive keyup for Space,
# N, R, Escape), sample, paused, keydown/keyup counts, three marker xy
# pairs, then RGB pixel counts and sums of x and y. Escape closes the
# window, leaving no marker or pixel data on the final row.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
demo="$root/src/demos/irrlicht/demo_IRR_paths.cpp"
cat >"$out/window.cpp" <<'CPP'
#include <array>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkLockTrajectory.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>

using namespace chrono;
using namespace chrono::irrlicht;
static void check(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}
#define require(condition) check(condition, #condition)

struct Receiver : irr::IEventReceiver {
    int presses = 0, releases = 0;
    bool step = false, reset = false;
    bool OnEvent(const irr::SEvent& event) override {
        if (event.EventType != irr::EET_KEY_INPUT_EVENT) return false;
        if (event.KeyInput.PressedDown) { ++presses; return false; }
        ++releases;
        // Give Space and Escape to Chrono's built-in ChIrrEventReceiver.
        if (event.KeyInput.Key == irr::KEY_KEY_N) return step = true;
        if (event.KeyInput.Key == irr::KEY_KEY_R) return reset = true;
        return false;
    }
};

static Window window(Display* d) {
    Window root, parent, *children;
    unsigned n;
    require(XQueryTree(d, DefaultRootWindow(d), &root, &parent, &children, &n));
    Window result = 0;
    for (unsigned i = 0; i < n; ++i) {
        char* name;
        if (XFetchName(d, children[i], &name)) {
            if (std::string(name) == "Chrono paths") result = children[i];
            XFree(name);
        }
    }
    XFree(children);
    return result;
}

int main(int argc, char** argv) {
    SetChronoDataPath(argv[1]);
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
CPP
sed -n '/^    ChSystemNSC sys;/,/^    sys.Add(glyphconstraint);/p' "$demo" >> "$out/window.cpp"
cat >>"$out/window.cpp" <<'CPP'
    Receiver events;
    auto vis = chrono_types::make_shared<ChVisualSystemIrrlicht>();
    vis->AttachSystem(&sys);
    vis->SetWindowSize(800, 600);
    vis->SetWindowTitle("Chrono paths");
    vis->SetDriverType(irr::video::EDT_BURNINGSVIDEO);
    vis->Initialize();
    require(vis->GetDevice() && vis->GetVideoDriver()->getDriverType() == irr::video::EDT_BURNINGSVIDEO);
    vis->AddCamera({0,4,-6});
    vis->AddTypicalLights();
    vis->AddUserEventReceiver(&events);
    vis->SetUtilityFlag(true);
    require(vis->Run());
    auto display = XOpenDisplay(nullptr);
    require(display != nullptr);
    Window win = window(display);
    require(win != 0);
    auto key = [&](KeySym sym, bool down) {
        XEvent e{};
        e.xkey.type = down ? KeyPress : KeyRelease;
        e.xkey.display = display;
        e.xkey.window = win;
        e.xkey.root = DefaultRootWindow(display);
        e.xkey.same_screen = True;
        e.xkey.keycode = XKeysymToKeycode(display, sym);
        require(XSendEvent(display, win, False, down ? KeyPressMask : KeyReleaseMask, &e));
        XSync(display, False);
        int before = down ? events.presses : events.releases;
        bool open = vis->Run();
        require((down ? events.presses : events.releases) == before + 1);
        return open;
    };
    std::array<ChBody*,3> bodies{wheel.get(), pendulum2.get(), pendulum.get()};
    std::array<ChVector3d,3> local{{{.5,-.5,0},{0,.5,0},{0,.5,0}}};
    std::array<ChCoordsys<>,3> initial{wheel->GetCoordsys(),pendulum2->GetCoordsys(),pendulum->GetCoordsys()};
    int index = 0;
    auto draw = [&](int op) {
        if (events.reset) {
            for (int i=0; i<3; ++i) bodies[i]->SetCoordsys(initial[i]);
            index = 0;
            vis->SetUtilityFlag(true);
            events.reset = false;
        }
        if (events.step || (op == 0 && !vis->GetUtilityFlag())) {
            if (index < 100) { sys.DoStepDynamics(.01); ++index; }
            if (index == 100 || events.step) vis->SetUtilityFlag(true);
            events.step = false;
        }
        // Exercise the original scene. Isolate the marker layer so the
        // comparison does not depend on lights, fonts or scene materials.
        vis->BeginScene();
        vis->Render();
        auto manager = vis->GetSceneManager()->getSceneCollisionManager();
        auto driver = vis->GetVideoDriver();
        driver->draw2DRectangle(irr::video::SColor(255,0,0,0), {0,0,800,600});
        out << op << ',' << index << ',' << vis->GetUtilityFlag() << ',' << events.presses << ',' << events.releases;
        std::array<irr::core::position2di,3> centers;
        for (int i=0; i<3; ++i) {
            auto p = bodies[i]->TransformPointLocalToParent(local[i]);
            auto xy = manager->getScreenCoordinatesFrom3DPosition({(float)p.x(),(float)p.y(),(float)p.z()});
            centers[i] = xy;
            out << ',' << xy.X << ',' << xy.Y;
            auto rgb = irr::video::SColor(255,i==0?255:0,i==1?255:0,i==2?255:0);
            driver->draw2DRectangle(rgb, {xy.X-2,xy.Y-2,xy.X+3,xy.Y+3});
        }
        vis->EndScene();
        require(vis->Run());
        XImage* image = XGetImage(display,win,0,0,800,600,AllPlanes,ZPixmap);
        require(image != nullptr);
        // Count and first moments of each primary channel over the window.
        unsigned totals[3][3] = {};
        for (int y=0; y<600; ++y) for (int x=0; x<800; ++x) {
            auto c = XGetPixel(image,x,y) & 0xffffff;
            if (!c) continue;
            int i = c==0xff0000 ? 0 : c==0x00ff00 ? 1 : c==0x0000ff ? 2 : -1;
            require(i >= 0);
            require(std::abs(x-centers[i].X) <= 2 && std::abs(y-centers[i].Y) <= 2);
            totals[i][0]++; totals[i][1]+=x; totals[i][2]+=y;
        }
        XDestroyImage(image);
        for (auto& t:totals) {
            require(t[0]==25);
            for (auto a:t) out << ',' << a;
        }
        out << '\n';
    };
    auto dispatch = [&](int id,KeySym sym) {
        require(key(sym,true)); draw(-id);
        require(key(sym,false)); draw(id);
    };
    draw(0);
    dispatch(1,XK_space);
    for (int i=0; i<32; ++i) draw(0);
    dispatch(1,XK_space);
    draw(0);
    dispatch(2,XK_n);
    draw(0);
    dispatch(1,XK_space);
    for (int i=0; i<68; ++i) draw(0);
    dispatch(3,XK_r);
    require(key(XK_Escape,true));
    draw(-4);
    require(!key(XK_Escape,false));
    vis.reset();
    require(window(display)==0);
    XCloseDisplay(display);
    require(index==0 && events.presses==6 && events.releases==6);
    out << 4 << ',' << index << ",1," << events.presses << ',' << events.releases;
    for (int i=0; i<15; ++i) out << ",0";
    out << '\n';
}
CPP
args=(-std=c++17 -O0 -g0 -DNDEBUG -DCH_API_COMPILE_IRRLICHT -DIGNORE_DEPRECATED_WARNING
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen"
    -isystem "${IRRLICHT_INCLUDE_DIR:-/usr/include/irrlicht}")
objects=()
for source in "$root"/src/chrono_irrlicht/*.cpp; do
    obj="$out/$(basename "${source%.cpp}").o"
    "${CXX:-$compiler}" "${args[@]}" -c "$source" -o "$obj"
    objects+=("$obj")
done
"${CXX:-$compiler}" "${args[@]}" "$out/window.cpp" "${objects[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lIrrlicht -lX11 -o "$out/window"
: > "$out/display"
Xvfb -displayfd 1 -nolisten tcp -screen 0 1024x768x24 > "$out/display" &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
for i in {1..100}; do
    if [[ -s "$out/display" ]]; then break; fi
    sleep .05
done
[[ -s "$out/display" ]]
DISPLAY=":$(cat "$out/display")" "$out/window" "$root/data/" "$out/cpp.csv"
