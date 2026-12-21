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

#include "iappui.h"

#include <QPointer>

#include <string>

class QWidget;
class QProgressDialog;
class QMessageBox;
class QLabel;

/**
 * Widget showing the progress of an operation opened via IAppUI::progressBegin().
 * - standard views below
 */
class ProgressView
{
public:
    static const int DefaultMinWidth; // minimum width of the standard views in pixels if the settings give none

    virtual ~ProgressView() = default;

    virtual void setValue(int value) = 0;
    virtual void setText(const std::string& text) = 0;
    virtual bool cancelRequested() const { return false; }
    virtual void end(ProgressSettings::CloseMode close_mode, const std::string& text) = 0;
};

/**
 * Standard view: progress dialog with bar, label and optional cancel button.
 * Notice: with CloseMode::WaitForUser the dialog stays open after end() and deletes itself when closed.
 */
class ProgressDialogView : public ProgressView
{
public:
    ProgressDialogView(const ProgressSettings& settings, QWidget* parent);
    virtual ~ProgressDialogView();

    void setValue(int value) override final;
    void setText(const std::string& text) override final;
    bool cancelRequested() const override final { return cancel_requested_; }
    void end(ProgressSettings::CloseMode close_mode, const std::string& text) override final;

private:
    QPointer<QProgressDialog> dialog_;
    QLabel*                   label_            = nullptr; // own label if aligned left
    bool                      cancel_requested_ = false;
    bool                      ended_            = false;
};

/**
 * Standard view: message box without buttons showing a text while the operation runs.
 */
class WaitBoxView : public ProgressView
{
public:
    WaitBoxView(const ProgressSettings& settings, QWidget* parent);
    virtual ~WaitBoxView();

    void setValue(int value) override final {}
    void setText(const std::string& text) override final;
    void end(ProgressSettings::CloseMode close_mode, const std::string& text) override final;

private:
    QPointer<QMessageBox> box_;
};
