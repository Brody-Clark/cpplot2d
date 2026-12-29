#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>
#define CPPLOT2D_IMPLEMENTATION
#define CPPLOT2D_TEST
#include "../../include/cpplot2d.h"

static void GetStraightDataset(std::vector<float>& x,std::vector<float>& y, int size)
{
    x.resize(size);
    y.resize(size);

    for(int i = 0; i < size; i++)
    {
        x[i] = i;
        y[i] = i;
    }

}
TEST_CASE("Small Scatter Plots", "[integration][performance][scatter][small]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 2);
    GetStraightDataset(x2, y2, 2);
    
    cpplot2d::PlotProperties props;
    props.theme = cpplot2d::Theme::Dark();
    props.showLegend = true;
    props.showGridLines = false;
    cpplot2d::Plot2D plot("small", "Test X", "Test Y", props);

    cpplot2d::ScatterStyle style1;
    style1.radius = 3;
    cpplot2d::ScatterProperties sProps;
    sProps.style = style1;
    sProps.label = "WWWWWWWWWWWWWWWWWWWWWWWWW";
    plot.AddPoints(x, y, sProps).AddLine(x, y);
    plot.Show(false);
    while(plot.Running())
        plot.Update();
}
TEST_CASE("Text Overflow", "[integration][performance][UI][text_overflow]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 2);
    GetStraightDataset(x2, y2, 2);

    cpplot2d::PlotProperties props;
    props.theme = cpplot2d::Theme::HighContrast();
    props.showLegend = true;
    props.showGridLines = false;
    std::string title(513, 'W');
    std::string xLabel(513, 'X');
    std::string yLabel(513, 'Y');
    cpplot2d::Plot2D plot(title, xLabel, yLabel, props);

    cpplot2d::ScatterStyle style1;
    style1.radius = 3;
    cpplot2d::ScatterProperties sProps;
    sProps.style = style1;
    sProps.label = "WWWWWWWWWWWWWWWWWWWWWWWWW";
    plot.AddPoints(x, y, sProps).AddLine(x, y);
    plot.Show();
}
TEST_CASE("Medium Scatter Plots", "[integration][performance][scatter][medium]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 20000);
    GetStraightDataset(x2, y2, 20000);
    
    cpplot2d::Plot2D plot("", "", "");
    cpplot2d::ScatterStyle style1;
    style1.radius = 3;
    cpplot2d::ScatterProperties sProps;
    sProps.style = style1;
    sProps.label = "custom label";
    plot.AddPoints(x, y)
        .AddPoints(x2, y2, sProps);
    plot.Show();
}
TEST_CASE("Large Scatter Plots", "[integration][performance][scatter][large]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 2000000);
    GetStraightDataset(x2, y2, 2000000);
    
    cpplot2d::Plot2D plot("large", "Test X", "Test Y");
    plot.AddPoints(x, y)
        .AddPoints(x2, y2);
    plot.Show();
}
TEST_CASE("Small Line Plots", "[integration][performance][line][small]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 2);
    GetStraightDataset(x2, y2, 2);
    
    
    cpplot2d::Plot2D plot("small", "Test X", "Test Y");
    plot.AddLine(x, y)
        .AddLine(x2, y2);
    plot.Show();
}
TEST_CASE("Medium Line Plots", "[integration][performance][line][medium]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 20000);
    GetStraightDataset(x2, y2, 20000);
    

    cpplot2d::Plot2D plot("medium", "Test X", "Test Y");
    plot.AddLine(x, y)
        .AddLine(x2, y2);
    plot.Show();
}

TEST_CASE("Large Line Plots", "[integration][performance][line][large]")
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> x2;
    std::vector<float> y2;

    GetStraightDataset(x, y, 2000000);
    GetStraightDataset(x2, y2, 2000000);
    
    
    cpplot2d::Plot2D plot("large", "Test X", "Test Y");
    plot.AddLine(x, y)
        .AddLine(x2, y2);
    plot.Show();
}

TEST_CASE("Showcase: sine and cosine", "[.][showcase]")
{
    std::vector<double> x;
    std::vector<double> sine;
    std::vector<double> cosine;
    for (int i = 0; i <= 600; ++i)
    {
        const double value = i * 0.02;
        x.push_back(value);
        sine.push_back(std::sin(value));
        cosine.push_back(std::cos(value));
    }

    cpplot2d::PlotProperties props;
    props.theme = cpplot2d::Theme::Light();
    cpplot2d::Plot2D plot("Sine and cosine", "x", "y", props);

    cpplot2d::LineStyle style;
    style.thickness = 2;
    style.color = cpplot2d::Color::DarkBlue();
    cpplot2d::LineProperties line;
    line.style = style;
    plot.AddLine(x, sine, line);
    style.color = cpplot2d::Color::DarkOrange();
    line.style = style;
    plot.AddLine(x, cosine, line);
    plot.Show();
}

TEST_CASE("Showcase: scatter clusters", "[.][showcase]")
{
    std::mt19937 generator(42);
    std::normal_distribution<double> normal(0.0, 1.0);
    std::vector<std::pair<double, double>> first;
    std::vector<std::pair<double, double>> second;
    std::vector<std::pair<double, double>> third;
    for (int i = 0; i < 160; ++i)
    {
        const double x1 = normal(generator);
        const double y1 = normal(generator);
        const double x2 = normal(generator);
        const double y2 = normal(generator);
        const double x3 = normal(generator);
        const double y3 = normal(generator);
        first.emplace_back(-2.5 + 0.7 * x1, 1.5 + 0.5 * y1);
        second.emplace_back(0.0 + 0.65 * x2, -1.2 + 0.45 * y2 + 0.2 * x2);
        third.emplace_back(2.5 + 0.7 * x3, 1.0 + 0.55 * y3 - 0.2 * x3);
    }

    cpplot2d::PlotProperties props;
    props.theme = cpplot2d::Theme::Light();
    cpplot2d::Plot2D plot("Scatter clusters", "x", "y", props);

    cpplot2d::ScatterStyle style;
    style.radius = 3;
    cpplot2d::ScatterProperties points;
    points.style = style;
    plot.AddPoints(first, points).AddPoints(second, points).AddPoints(third, points);
    plot.Show();
}

TEST_CASE("Showcase: sampled wave", "[.][showcase]")
{
    std::vector<double> x;
    std::vector<double> wave;
    std::vector<double> sampleX;
    std::vector<double> samples;
    for (int i = 0; i <= 500; ++i)
    {
        const double value = i * 0.02;
        const double y = std::exp(-0.15 * value) * std::sin(2.0 * value);
        x.push_back(value);
        wave.push_back(y);
        if (i % 20 == 0)
        {
            sampleX.push_back(value);
            samples.push_back(y);
        }
    }

    cpplot2d::PlotProperties props;
    props.theme = cpplot2d::Theme::Light();
    cpplot2d::Plot2D plot("Sampled wave", "x", "y", props);

    cpplot2d::LineStyle lineStyle;
    lineStyle.color = cpplot2d::Color::DarkBlue();
    lineStyle.thickness = 2;
    cpplot2d::LineProperties line;
    line.style = lineStyle;
    cpplot2d::ScatterStyle pointStyle;
    pointStyle.color = cpplot2d::Color::DarkOrange();
    pointStyle.radius = 4;
    cpplot2d::ScatterProperties points;
    points.style = pointStyle;
    plot.AddLine(x, wave, line).AddPoints(sampleX, samples, points);
    plot.Show();
}