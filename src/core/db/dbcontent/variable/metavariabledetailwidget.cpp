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

#include "dbcontent/variable/metavariabledetailwidget.h"
#include "appstate.h"
#include "dbcontent/variable/metavariable.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/variable/variableselectionwidget.h"
#include "logger.h"

#include <QLabel>
#include <QLineEdit>
#include <QTextEdit>
#include <QFormLayout>
#include <QPushButton>

using namespace std;

namespace dbContent
{

MetaVariableDetailWidget::MetaVariableDetailWidget(DBContentManager& dbcont_man, QWidget *parent)
    : QWidget(parent), dbcont_man_(dbcont_man)
{
    QVBoxLayout* main_layout = new QVBoxLayout();

    QFormLayout* form_layout = new QFormLayout();

    name_edit_ = new QLineEdit();
    connect(name_edit_, &QLineEdit::editingFinished,
            this, &MetaVariableDetailWidget::nameEditedSlot);
    name_edit_->setDisabled(true);
    form_layout->addRow("Name", name_edit_);

    description_edit_ = new QTextEdit();
    description_edit_->setWordWrapMode(QTextOption::WrapMode::WrapAnywhere);
    connect(description_edit_, &QTextEdit::textChanged,
            this, &MetaVariableDetailWidget::descriptionChangedSlot);

    form_layout->addRow("Description", description_edit_);

    // generated from the variables
    content_label_ = new QLabel();
    content_label_->setTextFormat(Qt::RichText);
    form_layout->addRow("Content", content_label_);

    for (auto dbcont_it = dbcont_man_.begin(); dbcont_it != dbcont_man_.end(); ++dbcont_it)
    {
        VariableSelectionWidget* var_sel = new VariableSelectionWidget(dbcont_man_, true);
        var_sel->showDBContentOnly(dbcont_it->first);

        //var_sel->setProperty("DBContent", dbcont_it->first.c_str());

        connect(var_sel, &VariableSelectionWidget::selectionChanged,
                this, &MetaVariableDetailWidget::variableChangedSlot);

        var_sel->setDisabled(true);

        selection_widgets_[dbcont_it->first] = var_sel;
        form_layout->addRow(dbcont_it->first.c_str(), var_sel);
    }

    main_layout->addLayout(form_layout);

    delete_button_ = new QPushButton("Delete");
    connect(delete_button_, &QPushButton::clicked,
            this, &MetaVariableDetailWidget::deleteVariableSlot);
    delete_button_->setDisabled(true);

    main_layout->addWidget(delete_button_);

    setLayout(main_layout);
}


void MetaVariableDetailWidget::show (MetaVariable& meta_var)
{
    bool expert_mode = dbcont_man_.appState().expertMode();

    loginf << "var '" << meta_var.name() << "' expert_mode " << expert_mode;

    has_current_entry_ = true;
    meta_var_ = &meta_var;

    name_edit_->setText(meta_var.name().c_str());
    name_edit_->setStyleSheet("");
    name_edit_->setToolTip("");
    name_edit_->setDisabled(false);
    name_edit_->setReadOnly(!expert_mode);

    {
        QSignalBlocker block(description_edit_);
        description_edit_->document()->setPlainText(meta_var.description().c_str());
    }
    description_edit_->setReadOnly(!expert_mode);

    content_label_->setText(meta_var.content(true).c_str());

    for (auto& sel_it : selection_widgets_)
    {
        logdbg << "var '" << meta_var.name() << "' exists in " << sel_it.first
               << " " << meta_var.existsIn(sel_it.first);

        if (meta_var.existsIn(sel_it.first))
            sel_it.second->selectedVariable(meta_var.getFor(sel_it.first));
        else
            sel_it.second->selectEmptyVariable();

        sel_it.second->setDisabled(false);
        sel_it.second->setReadOnly(!expert_mode);

    }

    delete_button_->setDisabled(!expert_mode);
}

void MetaVariableDetailWidget::clear()
{
    has_current_entry_ = false;
    meta_var_ = nullptr;

    name_edit_->setText("");
    name_edit_->setDisabled(true);

    {
        QSignalBlocker block(description_edit_);
        description_edit_->document()->setPlainText("");
    }
    description_edit_->setReadOnly(true);

    content_label_->setText("");

    for (auto& sel_it : selection_widgets_)
    {
        sel_it.second->selectEmptyVariable();
        sel_it.second->setDisabled(true);
    }

    delete_button_->setDisabled(true);
}

void MetaVariableDetailWidget::nameEditedSlot()
{
    traced_assert(name_edit_);

    // also emitted when the focus leaves the read only field
    if (!has_current_entry_ || name_edit_->isReadOnly())
        return;

    string new_name = name_edit_->text().trimmed().toStdString();

    loginf << "name '" << new_name << "'";

    traced_assert(meta_var_);

    // also called when the focus leaves the unchanged name
    if (new_name == meta_var_->name())
    {
        name_edit_->setStyleSheet("");
        name_edit_->setToolTip("");
        return;
    }

    if (new_name.empty())
    {
        name_edit_->setStyleSheet(dbcont_man_.appState().lineEditInvalidStyle());
        name_edit_->setToolTip("Meta variable name must not be empty");
        return;
    }

    if (dbcont_man_.existsMetaVariable(new_name))
    {
        name_edit_->setStyleSheet(dbcont_man_.appState().lineEditInvalidStyle());
        name_edit_->setToolTip(("Meta variable name '" + new_name + "' already in use").c_str());
        return;
    }

    name_edit_->setStyleSheet("");
    name_edit_->setToolTip("");

    const string old_name = meta_var_->name();

    dbcont_man_.renameMetaVariable(old_name, new_name);

    emit metaVariableRenamedSignal(old_name, new_name);
}

void MetaVariableDetailWidget::variableChangedSlot()
{
    loginf;

    if (!has_current_entry_)
        return;

    VariableSelectionWidget* sel_widget = dynamic_cast<VariableSelectionWidget*>(QObject::sender());
    traced_assert(sel_widget);
    traced_assert(meta_var_);

    if (sel_widget->hasVariable())
    {
        meta_var_->set(sel_widget->selectedVariable());
    }
    else
    {
        // none selected => the content has no variable anymore
        const std::string dbcont_name = sel_widget->onlyDBContentName();

        if (meta_var_->existsIn(dbcont_name))
            meta_var_->removeVariable(dbcont_name);
    }

    // generated from the sub-variables
    content_label_->setText(meta_var_->content(true).c_str());
}

void MetaVariableDetailWidget::descriptionChangedSlot()
{
    if (!has_current_entry_ || description_edit_->isReadOnly())
        return;

    traced_assert(meta_var_);

    meta_var_->description(description_edit_->document()->toPlainText().trimmed().toStdString());
}

void MetaVariableDetailWidget::deleteVariableSlot()
{
    loginf;

    traced_assert(has_current_entry_);
    traced_assert(meta_var_);

    dbcont_man_.deleteMetaVariable(meta_var_->name());

    // the shown meta variable is gone
    clear();

    emit metaVariableDeletedSignal();
}

}

