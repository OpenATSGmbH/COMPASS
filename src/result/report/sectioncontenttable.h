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

#include "report/sectioncontent.h"
#include "report/reportdefs.h"

#include "json_fwd.hpp"

#include <QVariant>
#include <QAbstractItemModel>
#include <QSortFilterProxyModel>
#include <QBrush>

#include <vector>
#include <functional>
#include <memory>

#include <boost/optional.hpp>

class TaskManager;
class Section;

class ViewableDataConfig;

namespace Utils
{
    class StringTable;
}

namespace ResultReport
{

/**
 */
class TableQSortFilterProxyModel : public QSortFilterProxyModel
{
    Q_OBJECT

public:

    TableQSortFilterProxyModel(QObject* parent=nullptr)
        : QSortFilterProxyModel(parent) {}

    bool showUnused() const
    {
        return show_unused_;
    }

    void showUnused(bool value)
    {
        show_unused_ = value;
    }

protected:
    bool show_unused_ {true};

    // unused rows are the inactive ones (e.g. targets not used in an evaluation)
    bool filterAcceptsRow(int source_row, const QModelIndex& source_parent) const override;

    // equal values in source row order => the order depends only on sort column and order
    bool lessThan(const QModelIndex& source_left, const QModelIndex& source_right) const override;
};

class SectionContentTableModel;

/**
 * Table content of a report section.
 * - owns its item model and sort / filter proxy (created on first use, main thread only), which the
 *   export and the table widget share => the export shows the rows in the order and filter of the UI
 * - holds the sort and filter state and applies it to the proxy, the widget only attaches to it
 */
class SectionContentTable : public SectionContent
{
public:
    enum ColumnFlag
    {
        ColumnHidden      = 1 << 0,
        ColumnNotExported = 1 << 1
    };

    enum SpecialRole
    {
        CellStyleRole = Qt::UserRole + 1,
        CellIconRole                      // icon file name, the table widget shows the icon
    };

    typedef std::map<std::pair<int,int>, unsigned int> CellStyles;
    typedef std::map<std::string, TableColumnGroup>    ColumnGroups;

    /**
     * File a table callback needs, asked for by the table widget before the callback runs.
     */
    struct FileRequest
    {
        std::string filter; // e.g. "CSV Files (*.csv)"
        std::string suffix; // default suffix, e.g. "csv"
    };

    typedef std::function<Result(const std::string& path)> FileCallBack;
    
    SectionContentTable(unsigned int id,
                        const std::string& name, 
                        unsigned int num_columns,
                        const std::vector<std::string>& headings, 
                        Section* parent_section, 
                        bool sortable=true, 
                        unsigned int sort_column=0, 
                        Qt::SortOrder sort_order=Qt::AscendingOrder);
    SectionContentTable(Section* parent_section);
    virtual ~SectionContentTable();

    virtual std::string resourceExtension() const override;

    virtual QWidget* createWidget() override;

    void enableTooltips();

    void addRow (const nlohmann::json::array_t& row,
                 const SectionContentViewable& viewable = SectionContentViewable(),
                 const std::string& section_link = "",
                 const std::string& section_figure = "", // in section_link section
                 const QVariant& viewable_index = QVariant(),
                 unsigned int row_style = 0);

    const nlohmann::json& getData(int row, int column) const;
    const nlohmann::json& getData(int row, const std::string& col_name) const;

    bool hasColumn(const std::string& col_name) const;
    int columnIndex(const std::string& col_name) const;

    void setColumnStyle(int column, unsigned int style);
    void setCellStyle(int row, int column, unsigned int style);

    unsigned int cellStyle(int row, int column) const;

    void setMaxRowCount(const boost::optional<int>& max_row_count);
    const boost::optional<int>& maxRowCount() const;

    size_t numRows() const;
    size_t numColumns() const;
    const std::vector<std::string>& headings() const;

    const ColumnGroups& columnGroups() const { return column_groups_; }
    void setColumnGroup(const std::string& name, 
                        const std::vector<int>& columns,
                        bool enabled = true);
    void enableColumnGroup(const std::string& name,
                           bool ok);
    bool hasColumnGroup(const std::string& name) const;
    bool columnGroupEnabled(const std::string& name) const;
    bool columnVisible(int column) const;
    bool columnsHidden() const;

    bool hasReference (unsigned int row) const;
    std::string reference (unsigned int row) const;

    bool showUnused() const;
    void showUnused(bool value);

    bool sortable() const { return sortable_; }

    SectionContentTableModel* itemModel() const;
    TableQSortFilterProxyModel* proxyModel() const;
    unsigned int fromProxy(unsigned int proxy_row) const;

    void registerCallBack(const std::string& name, const std::function<void()>& func);
    void registerFileCallBack(const std::string& name,
                              const FileRequest& request,
                              const FileCallBack& func);

    std::vector<std::string> callBackNames() const;
    const FileRequest* callBackFileRequest(const std::string& name) const;
    void executeCallback(const std::string& name);
    Result executeFileCallback(const std::string& name, const std::string& path);

    void toggleShowUnused();

    std::string lastUsedPath();

    QVariant data(const QModelIndex& index, int role) const;
    QVariant data(int row, int col, int role) const;
    std::pair<Qt::ItemFlags, bool> flags(const QModelIndex &index) const;
    
    bool clicked(unsigned int row);
    void doubleClicked(unsigned int row);

    nlohmann::json jsonConfig() const override final;
    bool configure(const nlohmann::json& j) override final;

    nlohmann::json exportContent(unsigned int row, 
                                 unsigned int col,
                                 ReportExportMode mode,
                                 bool* ok = nullptr) const;
    nlohmann::json exportContent(unsigned int row,
                                 ReportExportMode mode) const;
    boost::optional<std::vector<nlohmann::json>> exportContent(ReportExportMode mode) const;

    nlohmann::json exportProxyContent(unsigned int row, 
                                      unsigned int col,
                                      ReportExportMode mode,
                                      bool* ok = nullptr) const;
    nlohmann::json exportProxyContent(unsigned int row,
                                      ReportExportMode mode) const;
    boost::optional<std::vector<nlohmann::json>> exportProxyContent(ReportExportMode mode) const;

    unsigned int numProxyRows () const;
    unsigned int numProxyColumns () const;
    std::vector<std::string> proxyHeadings() const;

    std::string csvText() const;
    std::string rowCSV(unsigned int proxy_row, bool export_headings) const;

    static boost::optional<QColor> cellTextColor(unsigned int style);
    static boost::optional<QColor> cellBGColor(unsigned int style);
    static std::string cellTextColorLatex(unsigned int style);
    static std::string cellBGColorLatex(unsigned int style);
    static boost::optional<std::pair<std::string, std::string>> cellIconFn(const nlohmann::json& data);
    static boost::optional<bool> cellChecked(const nlohmann::json& data);
    static void cellFont(QFont& font, unsigned int style);
    static bool cellIsInactive(unsigned int style);
    static bool cellShowsText(unsigned int style);
    static bool cellShowsCheckBox(unsigned int style);
    static bool cellShowsIcon(unsigned int style);
    static bool cellShowsSpecialFont(unsigned int style);
    static bool cellFontIsBold(unsigned int style);
    static bool cellFontIsItalic(unsigned int style);
    static bool cellFontIsStrikeOut(unsigned int style);
    static std::string cellStyle2String(unsigned int style);

    static const std::string FieldHeadings;
    static const std::string FieldSortable;
    static const std::string FieldSortColumn;
    static const std::string FieldSortOrder;
    static const std::string FieldRows;
    static const std::string FieldAnnotations;
    static const std::string FieldColumnStyles;
    static const std::string FieldCellStyles;
    static const std::string FieldShowTooltips;
    static const std::string FieldMaxRowCount;
    static const std::string FieldColumnGroups;

    static const std::string FieldDocColumns;
    static const std::string FieldDocData;
    static const std::string FieldDocPath;

    static const std::string FieldAnnoFigureID;
    static const std::string FieldAnnoSectionLink;
    static const std::string FieldAnnoSectionFigure;
    static const std::string FieldAnnoOnDemand;
    static const std::string FieldAnnoIndex;
    static const std::string FieldAnnoStyle;

    static const std::string FieldColGroupName;
    static const std::string FieldColGroupColumns;
    static const std::string FieldColGroupEnabledOnInit;

    static const std::string FieldConfigShowUnused;     // view state (jsonConfig / configure)
    static const std::string FieldConfigColGroupStates; // view state (jsonConfig / configure)

    static const QColor ColorTextRed;
    static const QColor ColorTextOrange;
    static const QColor ColorTextGreen;
    static const QColor ColorTextGray;

    static const QColor ColorBGRed;
    static const QColor ColorBGOrange;
    static const QColor ColorBGGreen;
    static const QColor ColorBGGray;
    static const QColor ColorBGYellow;

    static const std::string ColorTextLatexRed;
    static const std::string ColorTextLatexOrange;
    static const std::string ColorTextLatexGreen;
    static const std::string ColorTextLatexGray;

    static const std::string ColorBGLatexRed;
    static const std::string ColorBGLatexOrange;
    static const std::string ColorBGLatexGreen;
    static const std::string ColorBGLatexGray;
    static const std::string ColorBGLatexYellow;

    static const double LatexIconWidth_cm;

    void toJSONText(std::string& str) const override final;

protected:
    void clearContent_impl() override final;

    void toJSON_impl(nlohmann::json& j) const override final; 
    void fillJSON(nlohmann::json& j, bool move_rows) const;
    bool fromJSON_impl(const nlohmann::json& j) override final;
    Result toJSONDocument_impl(nlohmann::json& j,
                               const std::string* resource_dir,
                               ReportExportMode export_style) const override final;

    bool loadOnDemand() override final;

    unsigned int addFigure (const SectionContentViewable& viewable);

    void createModels() const;
    void resetModel(const std::function<void()>& func);

    void updateGroupColumns(bool update_widget = true);
    void updateGroupColumns(const TableColumnGroup& col_group,
                            bool update_widget = true);

    unsigned int               num_columns_      {0};
    unsigned int               num_columns_proxy_{0};
    std::vector<std::string>   headings_;
    std::vector<unsigned int>  column_styles_;
    std::vector<unsigned char> column_flags_;
    
    bool          sortable_     {true};
    unsigned int  sort_column_  {0};
    Qt::SortOrder sort_order_   {Qt::AscendingOrder};

    bool show_unused_   {false};
    bool show_tooltips_ {false};

    boost::optional<int> max_row_count_;

    /**
     * Describes figures and links attached to a table row.
     */
    struct RowAnnotation
    {
        boost::optional<unsigned int> figure_id;         // content id of a figure in the containing section
        std::string                   section_link;      // link to another section
        std::string                   section_figure;    // figure in the linked section
        bool                          on_demand = false; // viewable is generated on-demand
        QVariant                      index;             // detail index
        unsigned int                  style = 0;         // row style flags
    };

    mutable std::vector<nlohmann::json> rows_;
    mutable std::vector<RowAnnotation>  annotations_;
    
    CellStyles    cell_styles_;
    ColumnGroups  column_groups_;
    unsigned int  latex_ref_column_ = 0;

    // created on first use; the proxy is declared last => destroyed before its source model
    mutable std::unique_ptr<SectionContentTableModel>   item_model_;
    mutable std::unique_ptr<TableQSortFilterProxyModel> proxy_model_;

    /**
     * Callback of the table's options menu: plain, or with a file asked for by the table widget.
     */
    struct CallBack
    {
        std::function<void()>        func;      // plain callback
        boost::optional<FileRequest> file;      // set => file callback
        FileCallBack                 file_func; // file callback
    };

    std::map<std::string, CallBack> callback_map_; // name -> callback, menu order by name
};

/**
 * Item model of a table content, owned by the content. Its signals report content changes to the table widget.
 */
class SectionContentTableModel : public QAbstractItemModel
{
    Q_OBJECT

signals:
    void columnVisibilityChangedSignal(); // column groups switched
    void contentLoadedSignal();           // on-demand rows loaded
    void showUnusedAboutToChangeSignal(); // the filter changes next, by a reset

public:
    SectionContentTableModel(SectionContentTable* content_table, QObject* parent = nullptr);
    virtual ~SectionContentTableModel() = default;

    QVariant data(const QModelIndex& index, int role = Qt::DisplayRole) const override;
    QVariant headerData(int section, Qt::Orientation orientation, int role = Qt::DisplayRole) const override;
    QModelIndex index(int row, int column, const QModelIndex& parent = QModelIndex()) const override;
    int rowCount(const QModelIndex& parent = QModelIndex()) const override;
    int columnCount(const QModelIndex& parent = QModelIndex()) const override;
    QModelIndex parent(const QModelIndex& index) const override;
    Qt::ItemFlags flags(const QModelIndex &index) const override;

    void executeAndReset(const std::function<void()>& func);

protected:
    bool canFetchMore(const QModelIndex &parent) const override;
    void fetchMore(const QModelIndex &parent) override;

private:
    SectionContentTable* content_table_ = nullptr;
};

}
