#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
#define CPPLOT2D_IMPLEMENTATION
#define CPPLOT2D_HEADLESS
#define CPPLOT2D_TEST
#include "../../include/cpplot2d.h"

namespace cpplot2d
{
class Plot2DTestAccessor
{
   public:
    using Point = Plot2D::Point;
    using WindowRect = Plot2D::WindowRect;

    static bool DoPointsIntersectRect(Plot2D& plot, const Point& p1, const Point& p2,
                                      const WindowRect& rect)
    {
        return plot.DoPointsIntersectRect(p1, p2, rect);
    }
};
}  // namespace cpplot2d

TEST_CASE("Basic test", "[plot]")
{
    std::vector<float> x(5000);
    std::vector<float> y(5000);
    for (int i = 0; i < 5000; i++)
    {
        x[i] = static_cast<float>(i) * 0.1f;
        y[i] = static_cast<float>(i) * 0.1f;
    }
    cpplot2d::Plot2D plot;
    CHECK(true);
}

TEST_CASE("Segment intersects rectangle", "[geometry]")
{
    cpplot2d::Plot2D plot;
    const cpplot2d::Plot2DTestAccessor::WindowRect rect(10, 0, 10, 0);

    CHECK(cpplot2d::Plot2DTestAccessor::DoPointsIntersectRect(
        plot, {-5, 5}, {15, 5}, rect));
    CHECK_FALSE(cpplot2d::Plot2DTestAccessor::DoPointsIntersectRect(
        plot, {-5, 12}, {15, 12}, rect));
    CHECK(cpplot2d::Plot2DTestAccessor::DoPointsIntersectRect(
        plot, {-1, 9}, {1, 11}, rect));
}

TEST_CASE("Light and grey themes provide visible series colors", "[theme]")
{
    const auto luminance = [](const cpplot2d::Color& color) {
        const auto channel = [](uint8_t value) {
            const double normalized = value / 255.0;
            return normalized <= 0.04045 ? normalized / 12.92
                                         : std::pow((normalized + 0.055) / 1.055, 2.4);
        };
        return 0.2126 * channel(color.r) + 0.7152 * channel(color.g) +
               0.0722 * channel(color.b);
    };
    const auto contrast = [&](const cpplot2d::Color& a, const cpplot2d::Color& b) {
        const double first = luminance(a);
        const double second = luminance(b);
        return (std::max(first, second) + 0.05) / (std::min(first, second) + 0.05);
    };

    for (const auto& theme : {cpplot2d::Theme::Light(), cpplot2d::Theme::Grey()})
    {
        REQUIRE(theme.seriesColors.size() == 8);
        for (size_t i = 0; i < theme.seriesColors.size(); ++i)
        {
            INFO("Series index: " << i);
            CHECK(contrast(theme.GetSeriesColor(i), theme.background) >= 3.0);
            CHECK(theme.GetSeriesColor(i + theme.seriesColors.size()) == theme.GetSeriesColor(i));
        }
        CHECK(contrast(theme.text, theme.background) >= 4.5);
        CHECK(contrast(theme.text, theme.secondaryBase) >= 4.5);
    }

    CHECK(cpplot2d::Theme::Grey().background == cpplot2d::Color::FromRGB(192, 192, 192));
}
