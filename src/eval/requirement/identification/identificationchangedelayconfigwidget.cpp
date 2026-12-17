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

#include "requirement/identification/identificationchangedelayconfigwidget.h"
#include "requirement/identification/change_delay.h"

#include "logger.h"
#include "traced_assert.h"

#include <QComboBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QLineEdit>

namespace EvaluationRequirement
{

/**
*/
IdentificationChangeDelayConfigWidget::IdentificationChangeDelayConfigWidget(IdentificationChangeDelayConfig& cfg)
:   ProbabilityBaseConfigWidget(cfg)
{
    traced_assert(prob_edit_);
    prob_edit_->setToolTip(QString::fromStdString(
        IdentificationChangeDelay::probabilityName(config().identificationType())));

    traced_assert(check_type_box_);

    identification_type_combo_ = new QComboBox;
    identification_type_combo_->addItem("Aircraft ID", QVariant((int)IdentificationChangeDelayConfig::IdentificationType::AircraftID));
    identification_type_combo_->addItem("Mode A", QVariant((int)IdentificationChangeDelayConfig::IdentificationType::ModeA));
    identification_type_combo_->setCurrentIndex((int)config().identificationType());

    connect(identification_type_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &IdentificationChangeDelayConfigWidget::identificationTypeChangedSlot);

    form_layout_->addRow("Identification Type", identification_type_combo_);

    max_delay_edit_ = new QLineEdit(QString::number(config().maxDelay()));
    max_delay_edit_->setValidator(new QDoubleValidator(0.1, 300.0, 2, this));
    max_delay_edit_->setToolTip("Maximum acceptable delay from the final reference value change"
                                " to the first test report with the new value");
    connect(max_delay_edit_, &QLineEdit::textEdited,
            this, &IdentificationChangeDelayConfigWidget::maxDelayEditSlot);

    form_layout_->addRow("Maximum Delay [s]", max_delay_edit_);

    min_stable_time_edit_ = new QLineEdit(QString::number(config().minStableTime()));
    min_stable_time_edit_->setValidator(new QDoubleValidator(0.0, 300.0, 2, this));
    min_stable_time_edit_->setToolTip("Minimum time a new reference value must hold to count as a"
                                      " change event (transitional code filter)");
    connect(min_stable_time_edit_, &QLineEdit::textEdited,
            this, &IdentificationChangeDelayConfigWidget::minStableTimeEditSlot);

    form_layout_->addRow("Minimum Stable Time [s]", min_stable_time_edit_);
}

/**
*/
IdentificationChangeDelayConfig& IdentificationChangeDelayConfigWidget::config()
{
    IdentificationChangeDelayConfig* config = dynamic_cast<IdentificationChangeDelayConfig*>(&config_);
    traced_assert(config);

    return *config;
}

/**
*/
void IdentificationChangeDelayConfigWidget::identificationTypeChangedSlot()
{
    auto data = identification_type_combo_->currentData();
    traced_assert(!data.isNull());

    auto id_type = (IdentificationChangeDelayConfig::IdentificationType)data.toInt();

    loginf << "value " << IdentificationChangeDelay::identificationName(id_type);

    config().identificationType(id_type);

    prob_edit_->setToolTip(QString::fromStdString(
        IdentificationChangeDelay::probabilityName(config().identificationType())));
}

/**
*/
void IdentificationChangeDelayConfigWidget::maxDelayEditSlot(QString value)
{
    loginf << "value " << value.toStdString();

    bool ok;
    float val = value.toFloat(&ok);

    if (ok)
        config().maxDelay(val);
    else
        loginf << "invalid value";
}

/**
*/
void IdentificationChangeDelayConfigWidget::minStableTimeEditSlot(QString value)
{
    loginf << "value " << value.toStdString();

    bool ok;
    float val = value.toFloat(&ok);

    if (ok)
        config().minStableTime(val);
    else
        loginf << "invalid value";
}

}
