#!/usr/bin/env bash
# Replay the original profiler with deterministic microsecond timestamps.
# bash src/tests/rust/profile.sh BUILD OUT
# cpp.csv (profile.csv), profile-cursor.csv and profile-report.txt
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
mkdir -p "$out/chrono/core"
# Substitute only ChTimer so recursion, tree order, and accounting use
# the original ChProfileManager, ChProfileNode and ChProfileIterator.
cat >"$out/chrono/core/ChTimer.h" <<'CPP'
#pragma once
namespace chrono {
inline unsigned long ticks = 0;
struct ChTimer {
    unsigned long start_us=0;
    void reset() {}
    void start() {start_us=ticks;}
    unsigned long GetTimeMicroseconds() const {return ticks-start_us;}
};
}
CPP
cat > "$out/profile.cpp" <<'CPP'
#include "chrono/utils/ChProfiler.cpp"
#include <iomanip>
#include <iostream>
#include <fstream>
#include <string_view>
using namespace chrono::utils;
using Manager=ChProfileManager;
static const char* names[]={"Root","Step","Contact","Solver","Jacobian","Export"};
void visit(ChProfileIterator* it, int phase, int depth) {
    int i=0;
    for(it->First(); !it->Is_Done(); it->Next(),++i) {
        int id=1;
        while(id<6 && names[id]!=it->Get_Current_Name()) ++id;
        if(id==6) throw 1;
        std::cout << phase << ',' << depth << ',' << id << ',' << it->Get_Current_Total_Calls()
                  << ',' << it->Get_Current_Total_Time() << ',' << Manager::Get_Frame_Count_Since_Reset()
                  << ',' << Manager::Get_Time_Since_Reset() << '\n';
        it->Enter_Child(i);
        visit(it,phase,depth+1);
        it->Enter_Parent();
        for(int j=0;j<i;j++) it->Next();
    }
}
void snapshot(int phase, unsigned long t) {
    chrono::ticks=t;
    auto it=Manager::Get_Iterator();
    std::cout << phase << ",0,0," << it->Get_Current_Parent_Total_Calls()
              << ',' << it->Get_Current_Parent_Total_Time() << ',' << Manager::Get_Frame_Count_Since_Reset()
              << ',' << Manager::Get_Time_Since_Reset() << '\n';
    visit(it,phase,1);
    Manager::Release_Iterator(it);
}
void begin(int name,unsigned long t) {chrono::ticks=t; Manager::Start_Profile(names[name]);}
void end(unsigned long t) {chrono::ticks=t; Manager::Stop_Profile();}
void cursor_report() {
    chrono::ticks=104100;
    Manager::Reset();
    chrono::ticks=104120;
    {
        ChProfileSample step(names[1]);
        begin(2,104140); end(104210);
        begin(3,104270);
        begin(3,104300); begin(4,104320); end(104395); end(104410); end(104520);
        chrono::ticks=104620;
    }
    begin(5,104670); end(104810);
    Manager::Increment_Frame_Counter();
    Manager::Increment_Frame_Counter();
    chrono::ticks=105100;
    auto it=Manager::Get_Iterator();
    std::ofstream rows("profile-cursor.csv");
    rows << std::setprecision(17);
    auto id=[](std::string_view name) {
        for(int i=0;i<6;i++) if(names[i]==name) return i;
        throw 1;
    };
    auto record=[&](int op,int arg=0) {
        const bool done=it->Is_Done();
        rows << op << ',' << arg << ',' << it->Is_Root() << ',' << done
             << ',' << id(it->Get_Current_Parent_Name()) << ',' << it->Get_Current_Parent_Total_Calls()
             << ',' << it->Get_Current_Parent_Total_Time() << ',' << (done?-1:id(it->Get_Current_Name()))
             << ',' << (done?0:it->Get_Current_Total_Calls()) << ',' << (done?0:it->Get_Current_Total_Time()) << '\n';
    };
    record(0);
    it->Next(); record(2);
    it->Enter_Child(1); record(3,1);
    it->Next(); record(2);
    it->Next(); record(2);
    it->First(); record(1);
    it->Enter_Child(0); record(3,0);
    it->Enter_Child(0); record(3,0);
    it->Enter_Parent(); record(4);
    it->Enter_Parent(); record(4);
    it->Enter_Child(5); record(3,5);
    it->Enter_Parent(); record(4);
    it->Enter_Parent(); record(4);
    it->Enter_Child(1); record(3,1);
    Manager::dumpAll();
    Manager::dumpRecursive(it,2);
    Manager::Release_Iterator(it);
    chrono::ticks=105110;
    Manager::Reset();
    begin(5,105150); end(105210);
    Manager::dumpAll();
}
int main(int argc, char**) {
    std::cout << std::setprecision(17);
    if (argc>1) {cursor_report(); return 0;}
    chrono::ticks=100;
    Manager::Reset();
    snapshot(0,100);
    begin(1,110); begin(2,135); end(196);
    begin(3,200); begin(3,220); begin(4,230); end(245); end(250);
    snapshot(1,255);
    end(271); end(300); Manager::Increment_Frame_Counter();
    begin(5,320); end(347);
    snapshot(2,360);
    begin(1,400); begin(3,425); end(500); begin(4,510); end(515); end(550);
    Manager::Increment_Frame_Counter();
    snapshot(3,590);
    chrono::ticks=600; Manager::Reset();
    snapshot(4,605);
    begin(1,611); begin(2,634); end(103040); end(103550);
    Manager::Increment_Frame_Counter();
    snapshot(5,103802);
    Manager::CleanupMemory();
    snapshot(6,103912);
}
CPP
"${CXX:-$compiler}" -std=c++17 -I"$out" -I"$root/src" -I"$build" "$out/profile.cpp" -o "$out/profile"
"$out/profile" >"$out/cpp.csv"
(cd "$out" && ./profile cursor >profile-report.txt)
