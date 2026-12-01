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

#include "evaluationstandardwidget.h"
#include "evaluationstandard.h"
#include "requirement/group.h"
#include "requirement/base/baseconfig.h"
#include "requirement/base/baseconfigwidget.h"
#include "logger.h"

#include <QVBoxLayout>
#include <QLabel>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSplitter>
#include <QSettings>
#include <QInputDialog>
#include "questiondialog.h"

#include <QMessageBox>
#include <QFormLayout>
#include <QCheckBox>

using namespace std;

EvaluationStandardWidget::EvaluationStandardWidget(EvaluationStandard& standard)
    : QWidget(), standard_(standard), standard_model_(standard)
{
    QVBoxLayout* main_layout = new QVBoxLayout();

    splitter_ = new QSplitter();
    splitter_->setOrientation(Qt::Horizontal);

    connect (&standard_, &EvaluationStandard::configChangedSignal,
            this, &EvaluationStandardWidget::standardConfigChangedSlot);

    tree_view_.reset(new QTreeView());
    tree_view_->setObjectName("standard_tree");
    tree_view_->setModel(&standard_model_);
    tree_view_->setRootIsDecorated(false);
    tree_view_->expandAll();

    tree_view_->setContextMenuPolicy(Qt::ContextMenuPolicy::CustomContextMenu);

    connect (tree_view_.get(), &QTreeView::customContextMenuRequested,
            this, &EvaluationStandardWidget::showContextMenu);
    connect (tree_view_.get(), &QTreeView::clicked,
            this, &EvaluationStandardWidget::itemClickedSlot);
    // connect (&standard_, &EvaluationStandard::selectionChanged,
    //         &standard_model_, &EvaluationStandardTreeModel::updateCheckStates);

    splitter_->addWidget(tree_view_.get());
    //req_layout->addWidget(tree_view_.get());

    // requirement widget container
    QScrollArea* scroll_area = new QScrollArea();
    scroll_area->setWidgetResizable(true);

    requirements_widget_ = new QWidget();
    requirements_widget_->setObjectName("requirement_stack"); // name used by the user manual screenshots

    QVBoxLayout* requirements_layout = new QVBoxLayout();
    requirements_layout->setContentsMargins(0, 0, 0, 0);
    requirements_widget_->setLayout(requirements_layout);

    scroll_area->setWidget(requirements_widget_);

    splitter_->addWidget(scroll_area);
    //req_layout->addWidget(scroll_area, 1);

    //qt hack: very big screen size x stretch 
    splitter_->setSizes({ 10000, 30000 });

    QSettings settings("COMPASS", ("EvalStandardWidget"+standard_.name()).c_str());
    if (settings.value("splitterSizes").isValid())
        splitter_->restoreState(settings.value("splitterSizes").toByteArray());

    //main_layout->addLayout(req_layout);
    main_layout->addWidget(splitter_);

    setContentsMargins(0, 0, 0, 0);
    setLayout(main_layout);

    // menu creation
    {
        QAction* add_action = menu_.addAction("Add Group");
        connect(add_action, &QAction::triggered, this, &EvaluationStandardWidget::addGroupSlot);
    }
}

EvaluationStandardWidget::~EvaluationStandardWidget()
{
    traced_assert(splitter_);

    QSettings settings("COMPASS", ("EvalStandardWidget"+standard_.name()).c_str());
    settings.setValue("splitterSizes", splitter_->saveState());
}

EvaluationStandardTreeModel& EvaluationStandardWidget::model()
{
    return standard_model_;
}

void EvaluationStandardWidget::showContextMenu(const QPoint& pos)
{
    traced_assert(tree_view_);

    QModelIndex index = tree_view_->indexAt(pos);
    if (!index.isValid())
        return;

    EvaluationStandardTreeItem* item = static_cast<EvaluationStandardTreeItem*>(index.internalPointer());
    traced_assert(item);

    //at the clicked item, not at the mouse cursor (e.g. a context menu opened with the keyboard)
    const QPoint global_pos = tree_view_->viewport()->mapToGlobal(pos);

    if (dynamic_cast<EvaluationStandard*>(item))
    {
        loginf << "got standard";

        //EvaluationStandard* std = dynamic_cast<EvaluationStandard*>(item);
        showMenu(global_pos);

    }
    else if (dynamic_cast<Group*>(item))
    {
        loginf << "got group";

        Group* group = dynamic_cast<Group*>(item);
        traced_assert(group);
        showGroupMenu(*group, global_pos);
    }
    else if (dynamic_cast<EvaluationRequirement::BaseConfig*>(item))
    {
        loginf << "got config";

        EvaluationRequirement::BaseConfig* config = dynamic_cast<EvaluationRequirement::BaseConfig*>(item);
        traced_assert(config);

        // the parent item of a requirement is its group
        auto* parent_item = static_cast<EvaluationStandardTreeItem*>(index.parent().internalPointer());
        Group* group = dynamic_cast<Group*>(parent_item);
        traced_assert(group);

        showRequirementMenu(*group, *config, global_pos);
    }
}

void EvaluationStandardWidget::standardConfigChangedSlot()
{
    model().beginReset();
    model().endReset();
    expandAll();
}

void EvaluationStandardWidget::itemClickedSlot(const QModelIndex& index)
{
    EvaluationStandardTreeItem* item = static_cast<EvaluationStandardTreeItem*>(index.internalPointer());
    traced_assert(item);

    if (dynamic_cast<EvaluationStandard*>(item))
    {
        loginf << "got standard";

        showRequirementWidget(createMainWidget());
    }
    else if (dynamic_cast<Group*>(item))
    {
        loginf << "got group";

        showRequirementWidget(nullptr);
    }
    else if (dynamic_cast<EvaluationRequirement::BaseConfig*>(item))
    {
        loginf << "got config";

        EvaluationRequirement::BaseConfig* config =
                dynamic_cast<EvaluationRequirement::BaseConfig*>(item);

        showRequirementWidget(config->widget());
    }
    else
        traced_assert(false);
}

void EvaluationStandardWidget::addGroupSlot()
{
    loginf << standard_.name();

    bool ok;
    QString text =
        QInputDialog::getText(this, tr("Group Name"),
                              tr("Specify a (unique) group name:"), QLineEdit::Normal, "", &ok);

    if (ok && !text.isEmpty())
    {
        std::string name = text.toStdString();

        if (!name.size())
        {
            QMessageBox m_warning(QMessageBox::Warning, "Adding Group Failed",
                                  "Group has to have a non-empty name.", QMessageBox::Ok, this);
            m_warning.exec();
            return;
        }

        if (standard_.hasGroup(name))
        {
            QMessageBox m_warning(QMessageBox::Warning, "Adding Group Failed",
                                  "Group with this name already exists.", QMessageBox::Ok, this);
            m_warning.exec();
            return;
        }

        model().beginReset();

        standard_.addGroup(name);

        model().endReset();
        expandAll();

        loginf << standard_.name() << ": added " << name;
    }
}

void EvaluationStandardWidget::deleteGroupSlot(Group& group)
{
    loginf << "standard " << standard_.name() << " group " << group.name();

    // the shown widget might belong to a requirement of the group
    showRequirementWidget(nullptr);

    model().beginReset();

    standard_.removeGroup (group.name());

    model().endReset();
    expandAll();
}

void EvaluationStandardWidget::addRequirementSlot(Group& group, const std::string& class_name)
{
    loginf << standard_.name() << ": class_name " << class_name;

    bool ok;
    QString text =
        QInputDialog::getText(this, tr("Requirement Name"),
                              tr("Specify a (unique) requirement name:"), QLineEdit::Normal,
                              "", &ok);

    if (!ok)
        return;

    std::string req_name;

    if (!text.isEmpty())
    {
        req_name = text.toStdString();
        if (!req_name.size())
        {
            QMessageBox m_warning(QMessageBox::Warning, "Adding Requirement Failed",
                                  "Requirement has to have a non-empty name.", QMessageBox::Ok, this);
            m_warning.exec();
            return;
        }

        if (group.hasRequirementConfig(req_name))
        {
            QMessageBox m_warning(QMessageBox::Warning, "Adding Requirement Failed",
                                  "Requirement with this name already exists.", QMessageBox::Ok, this);
            m_warning.exec();
            return;
        }
    }

    std::string req_short_name;

    text =  QInputDialog::getText(this, tr("Requirement Short Name"),
                                 tr("Specify a requirement short name:"), QLineEdit::Normal,
                                 "", &ok);

    if (!ok)
        return;

    if (!text.isEmpty())
        req_short_name = text.toStdString();

    loginf << group.name() << ": class_name " << class_name
           << " req_name '" << req_name << "' req_short_name '" << req_short_name << "'";

    if (req_name.size() && req_short_name.size())
    {
        model().beginReset();

        group.addRequirementConfig(class_name, req_name, req_short_name);

        model().endReset();
        expandAll();
    }
    else
    {
        QMessageBox m_warning(QMessageBox::Warning, "Adding Requirement Failed",
                              "Requirement has to have a non-empty name and short name.", QMessageBox::Ok, this);
        m_warning.exec();
        return;
    }
}

void EvaluationStandardWidget::deleteRequirementSlot(Group& group, EvaluationRequirement::BaseConfig& req)
{
    loginf << group.name();

    // QAction* action = dynamic_cast<QAction*>(QObject::sender());
    // traced_assert(action);

    //QVariant data = action->data();
    //traced_assert(data.isValid());

    //string name = data.toString().toStdString();
    string name = req.name();

    if (QuestionDialog::ask(nullptr, "Delete Requirement",
            ("Confirm to delete requirement '" + name + "'").c_str()))
    {
        // the shown widget might belong to the requirement
        showRequirementWidget(nullptr);

        model().beginReset();

        group.removeRequirementConfig(name);

        model().endReset();
        expandAll();
    }
}

void EvaluationStandardWidget::expandAll()
{
    tree_view_->expandAll();
}

void EvaluationStandardWidget::showRequirementWidget(QWidget* widget)
{
    traced_assert(requirements_widget_);

    // widgets are created on demand => only the shown one exists, deleting it removes it from the layout
    delete requirement_widget_;
    requirement_widget_ = widget;

    if (requirement_widget_)
        requirements_widget_->layout()->addWidget(requirement_widget_);
}

void EvaluationStandardWidget::showMenu (const QPoint& global_pos)
{
    menu_.exec(global_pos);
}

void EvaluationStandardWidget::showGroupMenu (Group& group, const QPoint& global_pos)
{
    QMenu menu;

    // menu creation
    {
        QAction* del_action = menu.addAction("Delete Group");
        connect(del_action, &QAction::triggered, [this,&group]() {this->deleteGroupSlot(group);});

        // requirements
        QMenu* req_menu = menu.addMenu("Add Requirement");

        //readable names in alphabetical order, the action adds the requirement of the class
        std::map<std::string, std::string> class_by_name;
        for (auto& req_it : Group::requirement_type_mapping_)
            class_by_name[ req_it.second ] = req_it.first;

        for (auto& name_it : class_by_name)
        {
            std::string class_name = name_it.second;
            QAction* action = req_menu->addAction(name_it.first.c_str());
            connect(action, &QAction::triggered, [this,&group,class_name]() {this->addRequirementSlot(group, class_name);});
        }

        menu.addSeparator();

        {
            QAction* sel_action = menu.addAction("Select All");
            connect(sel_action, &QAction::triggered, [this,&group]() {
                group.useAll();
                this->model().updateCheckStates();
            });

            QAction* unsel_action = menu.addAction("Deselect All");
            connect(unsel_action, &QAction::triggered, [this,&group]() {
                group.useNone();
                this->model().updateCheckStates();
            });
        }
    }

    menu.exec(global_pos);
}

void EvaluationStandardWidget::showRequirementMenu (Group& group,
                                                    EvaluationRequirement::BaseConfig& req,
                                                    const QPoint& global_pos)
{
    QMenu menu;

    QAction* del_action = menu.addAction("Delete Requirement");
    connect(del_action, &QAction::triggered, [this,&group,&req]() {this->deleteRequirementSlot(group, req);});

    menu.exec(global_pos);
}

QWidget* EvaluationStandardWidget::createMainWidget()
{
    QWidget* widget = new QWidget();

    QFormLayout* layout = new QFormLayout();

    // max ref time diff
    QLineEdit* ref_max_time_diff_edit =
        new QLineEdit(QString::number(standard_.referenceMaxTimeDiff()));
    ref_max_time_diff_edit->setValidator(new QDoubleValidator(0.1, 30.0, 2, this));
    connect(ref_max_time_diff_edit, &QLineEdit::textEdited, 
        this, &EvaluationStandardWidget::refMaxTimeDiffEditSlot);

    layout->addRow("Reference Maximum Time Difference [s]", ref_max_time_diff_edit);

    // target selection
    QCheckBox* ignore_primary_only_check = new QCheckBox();
    ignore_primary_only_check->setChecked(standard_.ignorePrimaryOnlyTargets());
    ignore_primary_only_check->setToolTip("Ignore targets without any secondary attributes"
                                          " (no Mode S address, aircraft identification,"
                                          " Mode 3/A code or Mode C code)");
    connect(ignore_primary_only_check, &QCheckBox::clicked,
            this, &EvaluationStandardWidget::toggleIgnorePrimaryOnlyTargetsSlot);

    layout->addRow("Ignore Primary Only Targets", ignore_primary_only_check);

    QCheckBox* ignore_non_adsb_check = new QCheckBox();
    ignore_non_adsb_check->setChecked(standard_.ignoreNonADSBTargets());
    ignore_non_adsb_check->setToolTip("Ignore targets never detected in ADS-B data (CAT021)");
    connect(ignore_non_adsb_check, &QCheckBox::clicked,
            this, &EvaluationStandardWidget::toggleIgnoreNonADSBTargetsSlot);

    layout->addRow("Ignore Non-ADSB Targets", ignore_non_adsb_check);

    QCheckBox* ignore_mode_ac_only_check = new QCheckBox();
    ignore_mode_ac_only_check->setChecked(standard_.ignoreModeACOnlyTargets());
    ignore_mode_ac_only_check->setToolTip("Ignore targets with a Mode 3/A or Mode C code but"
                                          " without any Mode S attribute, for standards that"
                                          " state their requirements for Mode S targets only");
    connect(ignore_mode_ac_only_check, &QCheckBox::clicked,
            this, &EvaluationStandardWidget::toggleIgnoreModeACOnlyTargetsSlot);

    layout->addRow("Ignore Mode A/C Only Targets", ignore_mode_ac_only_check);

    //QLineEdit* ref_min_acc_edit = new QLineEdit(QString::number(standard_.referenceMinAccuracy()));
    //ref_min_acc_edit->setValidator(new QDoubleValidator(0.1, 1000.0, 1, this));
    //connect(ref_min_acc_edit, &QLineEdit::textEdited,
    //    this, &EvaluationStandardWidget::refMinAccEditSlot);

    //layout->addRow("Reference Minimum Accuracy [m]", ref_min_acc_edit);

    widget->setLayout(layout);

    return widget;
}

void EvaluationStandardWidget::toggleIgnorePrimaryOnlyTargetsSlot(bool checked)
{
    loginf << "value " << checked;

    standard_.ignorePrimaryOnlyTargets(checked);
}

void EvaluationStandardWidget::toggleIgnoreNonADSBTargetsSlot(bool checked)
{
    loginf << "value " << checked;

    standard_.ignoreNonADSBTargets(checked);
}

void EvaluationStandardWidget::toggleIgnoreModeACOnlyTargetsSlot(bool checked)
{
    loginf << "value " << checked;

    standard_.ignoreModeACOnlyTargets(checked);
}

void EvaluationStandardWidget::refMaxTimeDiffEditSlot(QString value)
{
    loginf << "value " << value.toStdString();

    bool ok;
    float val = value.toFloat(&ok);

    if (ok)
        standard_.referenceMaxTimeDiff(val);
    else
        loginf << "invalid value";
}

//void EvaluationStandardWidget::refMinAccEditSlot(QString value)
//{
//    loginf << "value " << value.toStdString();

//    bool ok;
//    float val = value.toFloat(&ok);

//    if (ok)
//        standard_.referenceMinAccuracy(val);
//    else
//        loginf << "invalid value";
//}

