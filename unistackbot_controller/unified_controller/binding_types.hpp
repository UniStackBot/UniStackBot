#pragma once
#include "unistackbot_algorithm/control/types.hpp"

#include <string>

namespace unistackbot_controller
{
inline void setObservationType(unistackbot_algorithm::ObservationBinding & row, const std::string & kind, const std::string & unit)
{
	using unistackbot_algorithm::FieldKind;
	using unistackbot_algorithm::Unit;
	if (kind == "velocity")
	{
		row.kind = FieldKind::kVelocity;
	}
	else
	{
		if (kind == "effort")
		{
			row.kind = FieldKind::kEffort;
		}
		else
		{
			if (kind == "discrete")
			{
				row.kind = FieldKind::kDiscrete;
			}
			else
			{
				if (kind == "raw")
				{
					row.kind = FieldKind::kRaw;
				}
				else
				{
					row.kind = FieldKind::kPosition;
				}
			}
		}
	}
	if (unit == "metre")
	{
		row.unit = Unit::kMetre;
	}
	else
	{
		if (unit == "metre_per_s")
		{
			row.unit = Unit::kMetrePerS;
		}
		else
		{
			if (unit == "nm")
			{
				row.unit = Unit::kNm;
			}
			else
			{
				if (unit == "newton")
				{
					row.unit = Unit::kNewton;
				}
				else
				{
					if (unit == "count")
					{
						row.unit = Unit::kCount;
					}
					else
					{
						if (unit == "raw")
						{
							row.unit = Unit::kRawUnit;
						}
						else
						{
							if (unit == "rad_per_s")
							{
								row.unit = Unit::kRadPerS;
							}
							else
							{
								row.unit = Unit::kRad;
							}
						}
					}
				}
			}
		}
	}
}

inline int channelIndex(const std::string & channel)
{
	if (channel == "position")
	{
		return 0;
	}
	else
	{
		if (channel == "velocity")
		{
			return 1;
		}
		else
		{
			if (channel == "effort")
			{
				return 2;
			}
			else
			{
				if (channel == "stiffness")
				{
					return 4;
				}
				else
				{
					if (channel == "damping")
					{
						return 5;
					}
					else
					{
						return -1;
					}
				}
			}
		}
	}
}
}
