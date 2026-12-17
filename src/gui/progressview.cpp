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

#include "progressview.h"

#include <QProgressDialog>
#include <QMessageBox>
#include <QLabel>

/***************************************************************************
 * ProgressDialogView
 ***************************************************************************/

/**
 * Configures the dialog as the progress dialogs on the data paths did before, then shows it
 * (at once, or deferred by the show delay).
 */
ProgressDialogView::ProgressDialogView(const ProgressSettings& settings, QWidget* parent)
{
    dialog_ = new QProgressDialog(parent);
    dialog_->setWindowTitle(QString::fromStdString(settings.title));

    if (settings.text_left_aligned)
    {
        label_ = new QLabel(QString::fromStdString(settings.text), dialog_);
        label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        dialog_->setLabel(label_);
    }
    else
    {
        dialog_->setLabelText(QString::fromStdString(settings.text));
    }

    dialog_->setRange(0, settings.steps);

    if (settings.cancellable)
    {
        dialog_->setCancelButtonText(QString::fromStdString(settings.cancel_text));
        QObject::connect(dialog_.data(), &QProgressDialog::canceled, dialog_.data(), [ this ] () { cancel_requested_ = true; });
    }
    else
    {
        dialog_->setCancelButton(nullptr);
    }

    dialog_->setWindowModality(settings.modal ? Qt::ApplicationModal : Qt::NonModal);
    // do not steal os focus from other applications when popping up
    dialog_->setAttribute(Qt::WA_ShowWithoutActivating, true);
    dialog_->setAutoClose(false);
    dialog_->setAutoReset(false);

    if (settings.min_width > 0)
        dialog_->setMinimumWidth(settings.min_width);

    if (settings.show_delay_ms > 0)
    {
        // deferred show: armed by the first setValue, shown once the minimum duration elapsed
        dialog_->setMinimumDuration(settings.show_delay_ms);
        dialog_->setValue(0);
    }
    else
    {
        dialog_->show();
    }
}

/**
 */
ProgressDialogView::~ProgressDialogView()
{
    if (!ended_)
        end(ProgressSettings::CloseMode::Auto, "");
}

/**
 */
void ProgressDialogView::setValue(int value)
{
    if (dialog_)
        dialog_->setValue(value);
}

/**
 */
void ProgressDialogView::setText(const std::string& text)
{
    if (label_)
        label_->setText(QString::fromStdString(text));
    else if (dialog_)
        dialog_->setLabelText(QString::fromStdString(text));
}

/**
 * Notice: the dialog is deleted later, end() may be called from one of its signals.
 */
void ProgressDialogView::end(ProgressSettings::CloseMode close_mode, const std::string& text)
{
    if (ended_)
        return;

    ended_ = true;

    if (!dialog_)
        return;

    if (close_mode == ProgressSettings::CloseMode::Auto)
    {
        dialog_->hide();
        dialog_->deleteLater();
        return;
    }

    // wait for the user: the dialog stays open with an "OK" button and deletes itself when closed
    if (!text.empty())
        setText(text);

    if (dialog_->maximum() > 0)
        dialog_->setValue(dialog_->maximum());

    QObject::disconnect(dialog_.data(), &QProgressDialog::canceled, nullptr, nullptr);

    dialog_->setCancelButtonText("OK");
    dialog_->setAttribute(Qt::WA_DeleteOnClose, true);

    QObject::connect(dialog_.data(), &QProgressDialog::canceled, dialog_.data(), &QProgressDialog::close);
}

/***************************************************************************
 * WaitBoxView
 ***************************************************************************/

/**
 * Configures the box as the "please wait" boxes on the data paths did before, then shows it.
 */
WaitBoxView::WaitBoxView(const ProgressSettings& settings, QWidget* parent)
{
    box_ = new QMessageBox(parent);
    box_->setWindowTitle(QString::fromStdString(settings.title));
    box_->setText(QString::fromStdString(settings.text));
    box_->setStandardButtons(QMessageBox::NoButton);

    if (settings.modal)
        box_->setWindowModality(Qt::ApplicationModal);
    else
        box_->setModal(false);

    // do not steal os focus from other applications when popping up
    box_->setAttribute(Qt::WA_ShowWithoutActivating, true);

    if (settings.min_width > 0)
        box_->setMinimumWidth(settings.min_width);

    box_->show();
}

/**
 */
WaitBoxView::~WaitBoxView()
{
    if (box_)
        end(ProgressSettings::CloseMode::Auto, "");
}

/**
 */
void WaitBoxView::setText(const std::string& text)
{
    if (box_)
        box_->setText(QString::fromStdString(text));
}

/**
 * Notice: the box is deleted later, end() may be called from one of its signals.
 */
void WaitBoxView::end(ProgressSettings::CloseMode close_mode, const std::string& text)
{
    if (!box_)
        return;

    if (close_mode == ProgressSettings::CloseMode::Auto)
    {
        box_->hide();
        box_->deleteLater();
        box_ = nullptr;
        return;
    }

    // wait for the user: the box stays open with an "OK" button and deletes itself when closed
    if (!text.empty())
        setText(text);

    box_->setStandardButtons(QMessageBox::Ok);
    box_->setAttribute(Qt::WA_DeleteOnClose, true);
    box_ = nullptr;
}
