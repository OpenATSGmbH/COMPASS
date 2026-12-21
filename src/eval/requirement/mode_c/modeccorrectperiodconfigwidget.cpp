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

#include "requirement/mode_c/modeccorrectperiodconfigwidget.h"
#include "requirement/mode_c/correct_period.h"

#include "logger.h"

#include <QCheckBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QLineEdit>

namespace EvaluationRequirement
{

/**
*/
ModeCCorrectPeriodConfigWidget::ModeCCorrectPeriodConfigWidget(ModeCCorrectPeriodConfig& cfg)
:   IntervalBaseConfigWidget(cfg)
{
    distance_value_edit_ = new QLineEdit(QString::number(config().maxDistanceFt()));
    distance_value_edit_->setValidator(new QDoubleValidator(0.0, 10000.0, 2, this));
    connect(distance_value_edit_, &QLineEdit::textEdited,
            this, &ModeCCorrectPeriodConfigWidget::distanceChanged);

    form_layout_->addRow("Maximum Offset [ft]", distance_value_edit_);

    level_flight_only_box_ = new QCheckBox();
    level_flight_only_box_->setChecked(config().levelFlightOnly());
    level_flight_only_box_->setToolTip("Use only reference updates in level flight (absolute reference ROCD at most the maximum level ROCD)");
    connect(level_flight_only_box_, &QCheckBox::toggled,
            this, &ModeCCorrectPeriodConfigWidget::levelFlightOnlyChanged);

    form_layout_->addRow("Level Flight Only", level_flight_only_box_);

    max_level_rocd_edit_ = new QLineEdit(QString::number(config().maxLevelROCDFtpm()));
    max_level_rocd_edit_->setValidator(new QDoubleValidator(0.0, 10000.0, 2, this));
    max_level_rocd_edit_->setToolTip("Maximum absolute reference ROCD of level flight");
    max_level_rocd_edit_->setEnabled(config().levelFlightOnly());
    connect(max_level_rocd_edit_, &QLineEdit::textEdited,
            this, &ModeCCorrectPeriodConfigWidget::maxLevelROCDChanged);

    form_layout_->addRow("Maximum Level ROCD [ft/min]", max_level_rocd_edit_);

    prob_edit_->setToolTip(QString::fromStdString(ModeCCorrectPeriod::probabilityNameStatic()));
}

/**
*/
ModeCCorrectPeriodConfig& ModeCCorrectPeriodConfigWidget::config()
{
    return static_cast<ModeCCorrectPeriodConfig&>(config_);
}

/**
*/
void ModeCCorrectPeriodConfigWidget::distanceChanged(const QString& value)
{
    loginf << "value " << value.toStdString();

    bool ok;
    float val = value.toFloat(&ok);

    if (ok)
        config().maxDistanceFt(val);
    else
        loginf << "invalid value";
}

/**
*/
void ModeCCorrectPeriodConfigWidget::levelFlightOnlyChanged(bool checked)
{
    config().levelFlightOnly(checked);
    max_level_rocd_edit_->setEnabled(checked);
}

/**
*/
void ModeCCorrectPeriodConfigWidget::maxLevelROCDChanged(const QString& value)
{
    bool ok;
    float val = value.toFloat(&ok);

    if (ok)
        config().maxLevelROCDFtpm(val);
    else
        loginf << "invalid value " << value.toStdString();
}

}
