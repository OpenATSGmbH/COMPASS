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

#include "filterfield.h"

#include "files.h"
#include "traced_assert.h"

#include <QKeyEvent>
#include <QLineEdit>
#include <QToolButton>
#include <QWidget>

/**
 * Notice: item_name names the listed things in tool tip and placeholder, e.g. "items", "targets".
 */
FilterField::FilterField(QWidget* list,
                         const QString& item_name,
                         QWidget* host)
:   QObject(host)
,   list_  (list)
{
    traced_assert(list_);
    traced_assert(host);

    button_ = new QToolButton(host);
    button_->setIcon(Utils::Files::IconProvider::getIcon("filter.png"));
    button_->setCheckable(true);
    button_->setAutoRaise(true);
    button_->setToolTip("Filter " + item_name + " (Ctrl+F)");

    connect(button_, &QToolButton::toggled, this, &FilterField::setOpen);

    edit_ = new QLineEdit(host);
    edit_->setPlaceholderText("Filter " + item_name + " (* and ? as wildcards, Escape closes)");
    edit_->setClearButtonEnabled(true);
    edit_->setVisible(false); // opened by the button

    connect(edit_, &QLineEdit::textChanged, this, &FilterField::filterChangedSignal);

    watch(button_);
    watch(edit_);
    watch(list_);
}

/**
 * Ctrl+F opens the field while the focus is in the given widget.
 */
void FilterField::watch(QWidget* widget)
{
    traced_assert(widget);

    widget->installEventFilter(this);
}

/**
 * Opens the field if closed, focuses it and selects its text => it can be overwritten right away.
 */
void FilterField::open()
{
    button_->setChecked(true);

    edit_->setFocus();
    edit_->selectAll();
}

/**
 * Closes and empties the field => all items are listed again (e.g. on database close).
 */
void FilterField::clear()
{
    button_->setChecked(false);
    edit_->clear();
}

/**
 * Ctrl+F (open the field) and Escape in the field (close it), whenever the focus is in a watched widget.
 * Notice: Taken via the ShortcutOverride => wins over window wide shortcuts with the same keys (e.g. a menu
 * Ctrl+F added later), which then still work everywhere else.
 */
bool FilterField::eventFilter(QObject* obj, QEvent* event)
{
    if (event->type() != QEvent::ShortcutOverride && event->type() != QEvent::KeyPress)
        return QObject::eventFilter(obj, event);

    auto* key_event = static_cast<QKeyEvent*>(event);

    const bool open  = key_event->matches(QKeySequence::Find);
    const bool close = obj == edit_ &&
                       key_event->key() == Qt::Key_Escape &&
                       key_event->modifiers() == Qt::NoModifier;

    if (!open && !close)
        return QObject::eventFilter(obj, event);

    // claim the key => it arrives as a key press instead of triggering a shortcut
    if (event->type() == QEvent::ShortcutOverride)
    {
        event->accept();
        return true;
    }

    if (open)
        this->open();
    else
        button_->setChecked(false);

    return true;
}

/**
 * Opens the field with the focus, or closes it: a closed field filters nothing (cleared), the focus
 * goes to the list so Ctrl+F still reaches the host.
 */
void FilterField::setOpen(bool open)
{
    edit_->setVisible(open);

    if (open)
    {
        edit_->setFocus();
        edit_->selectAll();
        return;
    }

    edit_->clear();
    list_->setFocus();
}
