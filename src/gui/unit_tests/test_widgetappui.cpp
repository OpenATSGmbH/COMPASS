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

#include "catch.hpp"

#include "widgetappui.h"
#include "progressview.h"

#include <QApplication>
#include <QProgressDialog>
#include <QMessageBox>
#include <QLabel>
#include <QPointer>
#include <QTimer>

namespace
{

/**
 * Visible top-level widget of the given type with the given window title, nullptr if there is none.
 */
template<typename T>
T* findTopLevel(const QString& title)
{
    for (auto w : QApplication::topLevelWidgets())
    {
        auto t = dynamic_cast<T*>(w);
        if (t && t->windowTitle() == title && t->isVisible())
            return t;
    }

    return nullptr;
}

}

TEST_CASE("WidgetAppUI standard progress dialog", "[gui][appui]")
{
    WidgetAppUI ui;

    ProgressSettings settings;
    settings.title     = "Test Progress Dialog";
    settings.text      = "Please wait";
    settings.steps     = 4;
    settings.min_width = 420;

    auto id = ui.progressBegin(settings);

    auto dialog = findTopLevel<QProgressDialog>("Test Progress Dialog");
    REQUIRE(dialog);

    CHECK(dialog->labelText() == "Please wait");
    CHECK(dialog->maximum() == 4);
    CHECK(dialog->minimumWidth() == 420);
    CHECK(dialog->windowModality() == Qt::ApplicationModal);
    CHECK(dialog->testAttribute(Qt::WA_ShowWithoutActivating));

    ui.progressSetValue(id, 2);
    ui.progressSetText(id, "Step 2");

    CHECK(dialog->value() == 2);
    CHECK(dialog->labelText() == "Step 2");
    CHECK(!ui.progressCancelRequested(id));

    ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");

    CHECK(!dialog->isVisible());
}

TEST_CASE("WidgetAppUI progress dialog options", "[gui][appui]")
{
    WidgetAppUI ui;

    ProgressSettings settings;
    settings.title = "Test Progress Options";
    settings.text  = "Please wait";

    SECTION("text aligned left in its own label")
    {
        settings.text_left_aligned = true;

        auto id = ui.progressBegin(settings);

        auto dialog = findTopLevel<QProgressDialog>("Test Progress Options");
        REQUIRE(dialog);

        auto label = dialog->findChild<QLabel*>();
        REQUIRE(label);
        CHECK(label->alignment() == (Qt::AlignLeft | Qt::AlignVCenter));
        CHECK(dialog->minimumWidth() == ProgressView::DefaultMinWidth);

        ui.progressSetText(id, "Step 2");
        CHECK(label->text() == "Step 2");

        // a longer text grows the dialog, it is not cut
        ui.progressSetText(id, "Sector Layer Some Long Sector Layer Name: Requirement Group Some Long Group Name\n"
                               "Requirement Some Long Requirement Name\nElapsed: 00:01:23 Remaining: 00:04:56");

        CHECK(dialog->width()  >= dialog->sizeHint().width());
        CHECK(dialog->height() >= dialog->sizeHint().height());
        CHECK(dialog->width()  >= label->sizeHint().width());

        ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");
    }

    SECTION("show delay defers the show")
    {
        settings.show_delay_ms = 700;

        auto id = ui.progressBegin(settings);

        CHECK(!findTopLevel<QProgressDialog>("Test Progress Options"));

        ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");
    }
}

TEST_CASE("WidgetAppUI ended progress dialog does not show again", "[gui][appui]")
{
    // the first setValue arms the dialog's show timer; an ended dialog lives on until its deferred delete runs,
    // so a running timer would show it again (e.g. over the next operation's dialog)
    auto activeTimers = [ ] (const QProgressDialog& dialog)
    {
        int active = 0;
        for (auto timer : dialog.findChildren<QTimer*>())
            if (timer->isActive())
                ++active;
        return active;
    };

    WidgetAppUI ui;

    ProgressSettings settings;
    settings.title = "Test Progress Ended";
    settings.steps = 4;

    SECTION("shown at once, value set after the show")
    {
        auto id = ui.progressBegin(settings);

        QPointer<QProgressDialog> dialog = findTopLevel<QProgressDialog>("Test Progress Ended");
        REQUIRE(dialog);

        ui.progressSetValue(id, 0);
        REQUIRE(activeTimers(*dialog) > 0);

        ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");

        REQUIRE(dialog);
        CHECK(!dialog->isVisible());
        CHECK(activeTimers(*dialog) == 0);
    }

    SECTION("deferred show, ended before it showed")
    {
        settings.title         = "Test Progress Ended Deferred"; // the dialog of the other section may still exist
        settings.show_delay_ms = 700;

        auto id = ui.progressBegin(settings);

        // not visible yet => not found by findTopLevel()
        QPointer<QProgressDialog> dialog;
        for (auto w : QApplication::topLevelWidgets())
            if (auto d = dynamic_cast<QProgressDialog*>(w); d && d->windowTitle() == "Test Progress Ended Deferred")
                dialog = d;
        REQUIRE(dialog);
        REQUIRE(activeTimers(*dialog) > 0);

        ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");

        REQUIRE(dialog);
        CHECK(!dialog->isVisible());
        CHECK(activeTimers(*dialog) == 0);
    }
}

TEST_CASE("WidgetAppUI wait box", "[gui][appui]")
{
    WidgetAppUI ui;

    ProgressSettings settings;
    settings.title = "Test Wait Box";
    settings.text  = "Loading data ...";
    settings.style = ProgressSettings::Style::WaitBox;

    auto id = ui.progressBegin(settings);

    auto box = findTopLevel<QMessageBox>("Test Wait Box");
    REQUIRE(box);

    CHECK(box->text() == "Loading data ...");
    CHECK(box->standardButtons() == QMessageBox::NoButton);
    CHECK(box->width() >= ProgressView::DefaultMinWidth);

    ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");

    CHECK(!box->isVisible());
}
