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

#include "rtcommand_defs.h"

#include <QObject>
#include <QString>

#include <string>
#include <utility>

namespace rtcommand
{

/**
 * Object lookup in a QObject tree by object name or object path ("a.b.c"), QtCore only.
 * Used for the command receivers and the signals of the wait conditions, below the configurables
 * (data, also headless) as well as below widgets (by the UI object resolver and the UI test commands).
 */
std::string objectName(const QString& obj_name);
void logObjectError(const QString& prefix, const QString& obj_name, FindObjectErrCode code);
std::pair<FindObjectErrCode, QObject*> findObjectNoPath(QObject* parent, const QString& obj_name = "");
std::pair<FindObjectErrCode, QObject*> findObject(QObject* parent, const QString& obj_name = "");
std::pair<QObject*, int> findSignal(QObject* parent, const QString& signal_name); // object and signal index

} // namespace rtcommand
