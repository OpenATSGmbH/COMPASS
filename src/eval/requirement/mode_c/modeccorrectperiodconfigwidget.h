/*
 * This file is part of OpenATS COMPASS.
 *
 * COMPASS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * COMPASS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with COMPASS. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "requirement/base/intervalbaseconfigwidget.h"

class QLineEdit;
class QCheckBox;

namespace EvaluationRequirement
{
class ModeCCorrectPeriodConfig;

/**
 * Configuration widget of the Mode C correct period requirement, created by ModeCCorrectPeriodConfig.
*/
class ModeCCorrectPeriodConfigWidget : public IntervalBaseConfigWidget
{
public:
    ModeCCorrectPeriodConfigWidget(ModeCCorrectPeriodConfig& cfg);
    virtual ~ModeCCorrectPeriodConfigWidget() = default;

protected:
    ModeCCorrectPeriodConfig& config();

    void distanceChanged(const QString& value);
    void levelFlightOnlyChanged(bool checked);
    void maxLevelROCDChanged(const QString& value);

    QLineEdit* distance_value_edit_  = nullptr;
    QCheckBox* level_flight_only_box_ = nullptr;
    QLineEdit* max_level_rocd_edit_   = nullptr;
};

}
