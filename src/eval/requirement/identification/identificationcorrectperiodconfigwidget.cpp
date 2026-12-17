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

#include "requirement/identification/identificationcorrectperiodconfigwidget.h"
#include "requirement/identification/correct_period.h"

#include "logger.h"
#include "traced_assert.h"

#include <QComboBox>
#include <QFormLayout>
#include <QLineEdit>

namespace EvaluationRequirement
{

/**
*/
IdentificationCorrectPeriodConfigWidget::IdentificationCorrectPeriodConfigWidget(IdentificationCorrectPeriodConfig& cfg)
:   IntervalBaseConfigWidget(cfg)
{
    prob_edit_->setToolTip(QString::fromStdString(IdentificationCorrectPeriod::probabilityName(config().identificationType())));

    identification_type_combo_ = new QComboBox;
    identification_type_combo_->addItem("Aircraft Address", QVariant((int)IdentificationCorrectPeriodConfig::IdentificationType::AircraftAddress));
    identification_type_combo_->addItem("Aircraft ID", QVariant((int)IdentificationCorrectPeriodConfig::IdentificationType::AircraftID));
    identification_type_combo_->addItem("Mode A", QVariant((int)IdentificationCorrectPeriodConfig::IdentificationType::ModeA));
    identification_type_combo_->setCurrentIndex((int)config().identificationType());

    connect(identification_type_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &IdentificationCorrectPeriodConfigWidget::identificationTypeChanged);

    form_layout_->addRow("Identification Type", identification_type_combo_);
}

/**
*/
IdentificationCorrectPeriodConfig& IdentificationCorrectPeriodConfigWidget::config()
{
    return static_cast<IdentificationCorrectPeriodConfig&>(config_);
}

/**
*/
void IdentificationCorrectPeriodConfigWidget::identificationTypeChanged()
{
    auto data = identification_type_combo_->currentData();
    traced_assert(!data.isNull());

    auto id_type = (IdentificationCorrectPeriodConfig::IdentificationType)data.toInt();

    loginf << "value " << IdentificationCorrectPeriod::identificationName(id_type);

    config().identificationType(id_type);

    prob_edit_->setToolTip(QString::fromStdString(IdentificationCorrectPeriod::probabilityName(config().identificationType())));
}

}
