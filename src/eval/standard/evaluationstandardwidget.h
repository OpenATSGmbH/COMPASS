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

class Group;

#include <QWidget>
#include <QModelIndex>
#include <QTreeView>
#include <QMenu>

#include <memory>

#include "evaluationstandardtreemodel.h"

class EvaluationStandard;

namespace EvaluationRequirement {
class BaseConfig;
}


class QTreeView;
class QSplitter;

class EvaluationStandardWidget : public QWidget
{
    Q_OBJECT

public slots:
    void standardConfigChangedSlot();

    void itemClickedSlot(const QModelIndex& index);
    void addGroupSlot();

    void deleteGroupSlot(Group& group);
    void addRequirementSlot(Group& group, const std::string& class_name);
    void deleteRequirementSlot(Group& group, EvaluationRequirement::BaseConfig& req);

    void refMaxTimeDiffEditSlot(QString value);
    void toggleIgnorePrimaryOnlyTargetsSlot(bool checked);
    void toggleIgnoreNonADSBTargetsSlot(bool checked);
    void toggleIgnoreModeACOnlyTargetsSlot(bool checked);
    //void refMinAccEditSlot(QString value);

public:
    EvaluationStandardWidget(EvaluationStandard& standard);
    virtual ~EvaluationStandardWidget();

    EvaluationStandardTreeModel& model();
    void expandAll();

    void showRequirementWidget(QWidget* widget); // can be nullptr

    void showMenu (const QPoint& global_pos);
    void showGroupMenu (Group& group, const QPoint& global_pos);
    void showRequirementMenu (Group& group,
                              EvaluationRequirement::BaseConfig& req,
                              const QPoint& global_pos);

protected:
    void showContextMenu(const QPoint& pos);

    EvaluationStandard& standard_;

    EvaluationStandardTreeModel standard_model_;
    std::unique_ptr<QTreeView> tree_view_;

    QSplitter* splitter_ {nullptr};

    QWidget* requirements_widget_{nullptr}; // container of the shown requirement widget
    QWidget* requirement_widget_{nullptr};  // shown requirement widget, created on demand, owned by the container

    QMenu menu_;

    QWidget* createMainWidget();
};

