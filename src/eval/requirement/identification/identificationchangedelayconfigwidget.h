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

#include "requirement/base/probabilitybaseconfigwidget.h"

class QLineEdit;
class QComboBox;

namespace EvaluationRequirement
{
class IdentificationChangeDelayConfig;

/**
 * Configuration widget of the identity change delay requirement, created by IdentificationChangeDelayConfig.
*/
class IdentificationChangeDelayConfigWidget : public ProbabilityBaseConfigWidget
{
    Q_OBJECT

public slots:
    void identificationTypeChangedSlot();
    void maxDelayEditSlot(QString value);
    void minStableTimeEditSlot(QString value);

public:
    IdentificationChangeDelayConfigWidget(IdentificationChangeDelayConfig& cfg);

protected:
    QComboBox* identification_type_combo_ {nullptr};
    QLineEdit* max_delay_edit_            {nullptr};
    QLineEdit* min_stable_time_edit_      {nullptr};

    IdentificationChangeDelayConfig& config();
};

}
