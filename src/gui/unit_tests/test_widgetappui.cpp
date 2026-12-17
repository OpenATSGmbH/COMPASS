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

        ui.progressSetText(id, "Step 2");
        CHECK(label->text() == "Step 2");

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

    ui.progressEnd(id, ProgressSettings::CloseMode::Auto, "");

    CHECK(!box->isVisible());
}
