// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#include <regex>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_postprocess/ChGnuPlot.h"

using namespace chrono;
using namespace chrono::postprocess;

namespace {

class GnuPlotInspector : public ChGnuPlot {
  public:
    GnuPlotInspector() : ChGnuPlot("__utest_gnuplot_unused.gpl") {}
    const std::string& Script() const { return m_commandfile; }
};

TEST(GnuPlot, MatlabColorSequenceDefinesAllSevenDistinctLinetypes) {
    GnuPlotInspector gplot;
    gplot.SetColorSequence(2);
    const std::string& script = gplot.Script();

    EXPECT_NE(script.find("set linetype 6 lc rgb '#4dbeee'"), std::string::npos);
    EXPECT_NE(script.find("set linetype 7 lc rgb '#a2142f'"), std::string::npos);
    EXPECT_EQ(script.find("set linetype 6 lc rgb '#a2142f'"), std::string::npos);
}

TEST(GnuPlot, InlineDataBlockNamesDoNotCollideAcrossSubplots) {
    GnuPlotInspector gplot;
    std::vector<double> x = {0.0, 1.0};
    std::vector<double> y = {1.0, 2.0};

    // 12 subplots (0..11): subplot 1 with 13 series has (idx=1, i=12)
    // and subplot 11 with 3 series has (idx=11, i=2).
    // Without a separator, both produce "$x112".
    for (int idx = 0; idx < 12; ++idx) {
        gplot.StartSubplot(3, 4, idx);
        int count = (idx == 1) ? 13 : (idx == 11 ? 3 : 1);
        for (int i = 0; i < count; ++i) {
            gplot.Plot(x, y, "s");
        }
    }
    gplot.EndSubplot();

    const std::string& script = gplot.Script();
    std::regex block_re(R"((\$x[0-9_]+)\s*<<\s*EOD)");
    std::set<std::string> seen;
    int total_blocks = 0;
    for (std::sregex_iterator it(script.begin(), script.end(), block_re), end; it != end; ++it) {
        const std::string name = (*it)[1].str();
        EXPECT_TRUE(seen.insert(name).second) << "Duplicate inline data block name: " << name;
        ++total_blocks;
    }
    // 10 subplots with 1 plot + subplot 1 with 13 plots + subplot 11 with 3 plots = 26 blocks.
    EXPECT_EQ(total_blocks, 26);
    EXPECT_EQ(seen.size(), 26u);
}

}  // namespace
