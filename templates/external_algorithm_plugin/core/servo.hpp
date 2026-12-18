#pragma once
#include <algorithm>
#include <cmath>

namespace example
{
struct Servo
{
	double lower;
	double upper;
	double speed;
	double position{};
	double target{};

	bool accepts(double value) const noexcept
	{
		return std::isfinite(value) && lower <= value && value <= upper;
	}
	void anchor(double value) noexcept
	{
		position = target = value;
	}
	double advance(double dt) noexcept
	{
		const double delta = speed * dt;
		position += std::clamp(target - position, -delta, delta);
		return position;
	}
};
}
