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

#include "compass_core_export.h"

#include <QObject>

class QEvent;
class QLineEdit;
class QToolButton;
class QWidget;

/**
 * Filter field of a list or table: a toggle button opening a line edit (* and ? as wildcards).
 * - button and edit are created with the host as parent, the host places them in its layout
 * - Ctrl+F opens the field (text selected), Escape in the field closes it, while the focus is in a watched widget
 * - closing clears the field => filterChangedSignal("") lists all again, the focus goes to the list
 */
class COMPASS_CORE_API FilterField : public QObject
{
    Q_OBJECT

public:
    FilterField(QWidget* list,
                const QString& item_name,
                QWidget* host);
    virtual ~FilterField() = default;

    QToolButton* button() const { return button_; }
    QLineEdit* edit() const { return edit_; }

    void watch(QWidget* widget);
    void open();
    void clear();

signals:
    void filterChangedSignal(const QString& text);

protected:
    bool eventFilter(QObject* obj, QEvent* event) override;

private:
    void setOpen(bool open);

    QWidget*     list_   = nullptr; // filtered list, gets the focus when the field closes
    QToolButton* button_ = nullptr; // checked => field open
    QLineEdit*   edit_   = nullptr;
};
