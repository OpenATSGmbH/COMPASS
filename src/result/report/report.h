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

#include "report/treeitem.h"

#include <memory>

#include <QObject>

#include "json_fwd.hpp"

class TaskResult;
class ITaskProvider;

namespace ResultReport
{

class Section;
class SectionContent;

/**
 */
class Report : public QObject, public TreeItem
{
    Q_OBJECT
signals:
    // emitted before clear() deletes all sections, while they still exist
    void aboutToClearSignal();
    // emitted by updateContents(): contents changed (e.g. on-demand contents cleared), shown section widgets are outdated
    void contentsChangedSignal();

public:
    Report(TaskResult* result);
    virtual ~Report();

    void clear();
    void updateContents();

    virtual TreeItem *child(int row) override;
    virtual int childCount() const override;
    virtual int columnCount() const override;
    virtual QVariant data(int column) const override;
    virtual int row() const override;

    std::shared_ptr<Section> rootSection();
    std::vector<std::shared_ptr<Section>> reportSections() const;
    std::vector<std::shared_ptr<SectionContent>> reportContents(bool with_hidden_content = false) const;

    bool hasSection(const std::string& id) const;
    Section& getSection (const std::string& id); // bla:bla2
    const Section& getSection (const std::string& id) const;

    std::vector<std::string> getReportSectionIDs(ReportExportMode* export_mode = nullptr) const;

    void setCurrentViewable(const nlohmann::json::object_t& data,
                            bool load_blocking = false,
                            bool open_view_deck = false);
    void unsetCurrentViewable();
    void setCurrentSection(const std::string& section_name, bool show_figure = false);
    std::shared_ptr<ResultReport::SectionContent> loadContent(ResultReport::Section* section, 
                                                              unsigned int content_id,
                                                              bool show_progress = false) const;

    const TaskResult& result() const { return *result_; }
    TaskResult& result() { return *result_; }

    const ITaskProvider& taskManager() const;
    ITaskProvider& taskManager();

    static const std::string FieldRootSection;

protected:
    void toJSON_impl(nlohmann::json& j) const override final;
    bool fromJSON_impl(const nlohmann::json& j) override final;
    Result toJSONDocument_impl(nlohmann::json& j, 
                               const std::string* resource_dir,
                               ReportExportMode export_style) const override final;

    TaskResult* result_ = nullptr;

    std::shared_ptr<Section> root_section_;
};

}
