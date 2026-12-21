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

#include "report/sectioncontenttable.h"
#include "report/sectioncontenttablewidget.h"
#include "report/section.h"
#include "report/sectioncontentfigure.h"
#include "report/report.h"
#include "report/reportexporter.h"
#include "taskresult.h"

#include "itaskprovider.h"
#include "appstate.h"
#include "dbcontentmanager.h"

#include "logger.h"
#include "stringconv.h"
#include "stringmat.h"
#include "asynctask.h"
#include "appui.h"
#include "files.h"

#include <QSortFilterProxyModel>
#include <QCoreApplication>
#include <QThread>

#include "traced_assert.h"
#include <type_traits>
#include <iostream>
#include <fstream>
#include <algorithm>

namespace ResultReport
{

/***************************************************************************************************
 * SectionContentTable
 ***************************************************************************************************/

const std::string SectionContentTable::FieldHeadings      = "headings";
const std::string SectionContentTable::FieldSortable      = "sortable";
const std::string SectionContentTable::FieldSortColumn    = "sort_column";
const std::string SectionContentTable::FieldSortOrder     = "order";
const std::string SectionContentTable::FieldRows          = "rows";
const std::string SectionContentTable::FieldAnnotations   = "annotations";
const std::string SectionContentTable::FieldColumnStyles  = "column_styles";
const std::string SectionContentTable::FieldCellStyles    = "cell_styles";
const std::string SectionContentTable::FieldShowTooltips  = "show_tooltips";
const std::string SectionContentTable::FieldMaxRowCount   = "max_row_count";
const std::string SectionContentTable::FieldColumnGroups  = "column_groups";

const std::string SectionContentTable::FieldDocColumns  = "columns";
const std::string SectionContentTable::FieldDocData     = "data";
const std::string SectionContentTable::FieldDocPath     = "path";

const std::string SectionContentTable::FieldAnnoFigureID      = "figure_id";
const std::string SectionContentTable::FieldAnnoSectionLink   = "section_link";
const std::string SectionContentTable::FieldAnnoSectionFigure = "section_figure";
const std::string SectionContentTable::FieldAnnoOnDemand      = "on_demand";
const std::string SectionContentTable::FieldAnnoIndex         = "index";
const std::string SectionContentTable::FieldAnnoStyle         = "style";

const std::string SectionContentTable::FieldColGroupName          = "name";
const std::string SectionContentTable::FieldColGroupColumns       = "column_indices";
const std::string SectionContentTable::FieldColGroupEnabledOnInit = "enabled_on_init";

const std::string SectionContentTable::FieldConfigShowUnused     = "show_unused";
const std::string SectionContentTable::FieldConfigColGroupStates = "col_group_states";

const QColor SectionContentTable::ColorTextRed    = Colors::TextRed;
const QColor SectionContentTable::ColorTextOrange = Colors::TextOrange;
const QColor SectionContentTable::ColorTextGreen  = Colors::TextGreen;
const QColor SectionContentTable::ColorTextGray   = Colors::TextGray;

const QColor SectionContentTable::ColorBGRed      = Colors::BGRed;
const QColor SectionContentTable::ColorBGOrange   = Colors::BGOrange;
const QColor SectionContentTable::ColorBGGreen    = Colors::BGGreen;
const QColor SectionContentTable::ColorBGGray     = Colors::BGGray;
const QColor SectionContentTable::ColorBGYellow   = Colors::BGYellow;

const std::string SectionContentTable::ColorTextLatexRed    = Colors::TextLatexRed;
const std::string SectionContentTable::ColorTextLatexOrange = Colors::TextLatexOrange;
const std::string SectionContentTable::ColorTextLatexGreen  = Colors::TextLatexGreen;
const std::string SectionContentTable::ColorTextLatexGray   = Colors::TextLatexGray;

const std::string SectionContentTable::ColorBGLatexRed      = Colors::BGLatexRed;
const std::string SectionContentTable::ColorBGLatexOrange   = Colors::BGLatexOrange;
const std::string SectionContentTable::ColorBGLatexGreen    = Colors::BGLatexGreen;
const std::string SectionContentTable::ColorBGLatexGray     = Colors::BGLatexGray;
const std::string SectionContentTable::ColorBGLatexYellow   = Colors::BGLatexYellow;

const double SectionContentTable::LatexIconWidth_cm = 0.5;

/**
 */
SectionContentTable::SectionContentTable(unsigned int id,
                                         const std::string& name,
                                         unsigned int num_columns,
                                         const std::vector<std::string>& headings,
                                         Section* parent_section,
                                         bool sortable,
                                         unsigned int sort_column,
                                         Qt::SortOrder sort_order)
:   SectionContent(ContentType::Table, id, name, parent_section)
,   num_columns_      (num_columns)
,   num_columns_proxy_(num_columns)
,   headings_         (headings)
,   column_styles_    (num_columns, 0)
,   column_flags_     (num_columns, 0)
,   sortable_         (sortable)
,   sort_column_      (sort_column)
,   sort_order_       (sort_order)
{
}

/**
 */
SectionContentTable::SectionContentTable(Section* parent_section)
:   SectionContent(ContentType::Table, parent_section)
{
}

/**
 */
SectionContentTable::~SectionContentTable() = default;

/**
 */
void SectionContentTable::enableTooltips()
{
    show_tooltips_ = true;
}

/**
 */
void SectionContentTable::addRow (const nlohmann::json::array_t& row,
                                  const SectionContentViewable& viewable,
                                  const std::string& section_link,
                                  const std::string& section_figure,
                                  const QVariant& viewable_index,
                                  unsigned int row_style)
{
    traced_assert(row.size() == num_columns_);

    rows_.push_back(row);

    //configure attached annotation
    RowAnnotation anno;
    anno.index          = viewable_index;
    anno.section_link   = section_link;
    anno.section_figure = section_figure;
    anno.on_demand      = viewable.on_demand;
    anno.style          = row_style;

    logdbg<< "'" << name() << "': viewable has callback " << viewable.hasCallback();

    if (!viewable.on_demand && viewable.hasCallback())
    {
        //add figure to containing section and remember id
        anno.figure_id = addFigure(viewable);
    }

    annotations_.push_back(anno);
}

/**
 */
const nlohmann::json& SectionContentTable::getData(int row, int column) const
{
    return rows_.at(row).at(column);
}

/**
 */
const nlohmann::json& SectionContentTable::getData(int row, const std::string& col_name) const
{
    int col = columnIndex(col_name);
    traced_assert(col >= 0);

    return getData(row, col);
}

/**
 */
bool SectionContentTable::hasColumn(const std::string& col_name) const
{
    return columnIndex(col_name) >= 0;
}

/**
 */
int SectionContentTable::columnIndex(const std::string& col_name) const
{
    auto it = std::find_if(headings_.begin(), headings_.end(), [ & ] (const std::string& cname) { return col_name == cname; });
    if (it == headings_.end())
        return -1;

    return (int)std::distance(headings_.begin(), it);
}

/**
 */
void SectionContentTable::setColumnStyle(int column, unsigned int style)
{
    column_styles_.at(column) = style;
}

/**
 */
void SectionContentTable::setCellStyle(int row, int column, unsigned int style)
{
    cell_styles_[ std::make_pair(column, row) ] = style;
}

/**
 */
unsigned int SectionContentTable::cellStyle(int row, int column) const
{
    unsigned int style = 0;

    // first add column style
    style |= column_styles_.at(column);

    // overide with row style
    style |= annotations_.at(row).style;

    // override with cell stlye if available
    if (!cell_styles_.empty())
    {
        auto it = cell_styles_.find(std::make_pair(column, row));
        if (it != cell_styles_.end())
            style |= it->second;
    }

    return style;
}

/**
 */
void SectionContentTable::setMaxRowCount(const boost::optional<int>& max_row_count)
{
    max_row_count_ = max_row_count;
}

/**
 */
const boost::optional<int>& SectionContentTable::maxRowCount() const
{
    return max_row_count_;
}

/**
 */
unsigned int SectionContentTable::addFigure(const SectionContentViewable& viewable)
{
    return parentSection()->addHiddenFigure(viewable);
}

/**
 * Creates the item model and the sort / filter proxy with the table's state (sorting, show unused).
 * Notice: main thread only, the proxy builds its mapping lazily on access.
 */
void SectionContentTable::createModels() const
{
    if (proxy_model_)
        return;

    traced_assert(!QCoreApplication::instance() ||
                  QThread::currentThread() == QCoreApplication::instance()->thread());

    SectionContentTable* table = const_cast<SectionContentTable*>(this); // the model reads the table

    item_model_.reset(new SectionContentTableModel(table));

    proxy_model_.reset(new TableQSortFilterProxyModel);
    proxy_model_->showUnused(show_unused_);
    proxy_model_->setSourceModel(item_model_.get());

    if (sortable_)
        proxy_model_->sort(sort_column_, sort_order_);
}

/**
 */
SectionContentTableModel* SectionContentTable::itemModel() const
{
    createModels();
    return item_model_.get();
}

/**
 * Proxy with the rows as shown and exported (filtered, sorted). A sort by the table view acts on it directly
 * and is runtime state, the stored default sorting stays.
 */
TableQSortFilterProxyModel* SectionContentTable::proxyModel() const
{
    createModels();
    return proxy_model_.get();
}

/**
 * Returns the table row of a shown (proxy) row.
 */
unsigned int SectionContentTable::fromProxy(unsigned int proxy_row) const
{
    auto proxy = proxyModel();

    traced_assert(proxy_row < (unsigned int)proxy->rowCount());

    QModelIndex index = proxy->index(proxy_row, 0);
    traced_assert(index.isValid());

    auto const source_index = proxy->mapToSource(index);
    traced_assert(source_index.isValid());

    return source_index.row();
}

/**
 * Runs func as a reset of the item model if it exists, the model is not created for it.
 */
void SectionContentTable::resetModel(const std::function<void()>& func)
{
    if (item_model_)
        item_model_->executeAndReset(func);
    else
        func();
}

/**
 */
std::string SectionContentTable::resourceExtension() const
{
    return ReportExporter::ExportTableFormat;
}

/**
 */
QWidget* SectionContentTable::createWidget()
{
    logdbg;

    //finalize some custom stuff before showing the table
    taskResult()->postprocessTable(this);

    if (isLocked())
        return lockStatePlaceholderWidget();

    //new widget each time, owned by the caller, it attaches to the models of the table
    auto widget = new SectionContentTableWidget(this);

    widget->updateColumnVisibility();
    widget->resizeContent();

    return widget;
}

/**
 */
void SectionContentTable::clearContent_impl()
{
    auto func = [ & ] ()
    {
        rows_.clear();
        annotations_.clear();
        cell_styles_.clear();
    };

    resetModel(func);
}

/**
 */
bool SectionContentTable::loadOnDemand()
{
    bool ok = false;

    auto func = [ & ] ()
    {
        ok = SectionContent::loadOnDemand();
    };

    BusyScope busy(taskResult()->taskManager().appState());

    resetModel(func);

    //a shown table resizes to its rows
    if (item_model_)
        emit item_model_->contentLoadedSignal();

    return ok;
}

namespace
{
    /**
     * Converts a json value to a QVariant for display purpose.
     */
    QVariant qVariantFromJSON(const nlohmann::json& j)
    {
        if (j.is_boolean())
            return QVariant::fromValue(j.get<bool>());
        else if (j.is_number_integer())
            return QVariant::fromValue(j.get<qint64>());  // or int, depending on your use case
        else if (j.is_number_unsigned())
            return QVariant::fromValue(j.get<quint64>());
        else if (j.is_number_float())
            return QVariant::fromValue(j.get<double>());
        else if (j.is_string())
            return QVariant::fromValue(QString::fromStdString(j.get<std::string>()));
        else if (j.is_null())
            return QVariant();
        else
            return QVariant();
    };
}

/**
 */
boost::optional<QColor> SectionContentTable::cellTextColor(unsigned int style)
{
    if (cellIsInactive(style))
        return boost::optional<QColor>();
    
    if (style & CellStyleTextColorRed)
        return ColorTextRed;
    else if (style & CellStyleTextColorOrange)
        return ColorTextOrange;
    else if (style & CellStyleTextColorGreen)
        return ColorTextGreen;
    else if (style & CellStyleTextColorGray)
        return ColorTextGray;

    return boost::optional<QColor>();
}

/**
 */
boost::optional<QColor> SectionContentTable::cellBGColor(unsigned int style)
{
    if (cellIsInactive(style))
        return ColorBGGray; 

    if (style & CellStyleBGColorRed)
        return ColorBGRed;
    else if (style & CellStyleBGColorOrange)
        return ColorBGOrange;
    else if (style & CellStyleBGColorGreen)
        return ColorBGGreen;
    else if (style & CellStyleBGColorGray)
        return ColorBGGray;
    else if (style & CellStyleBGColorYellow)
        return ColorBGYellow;

    return boost::optional<QColor>();
}

/**
 */
std::string SectionContentTable::cellTextColorLatex(unsigned int style)
{
    if (cellIsInactive(style))
        return ""; 

    if (style & CellStyleTextColorRed)
        return ColorTextLatexRed;
    else if (style & CellStyleTextColorOrange)
        return ColorTextLatexOrange;
    else if (style & CellStyleTextColorGreen)
        return ColorTextLatexGreen;
    else if (style & CellStyleTextColorGray)
        return ColorTextLatexGray;

    return "";
}

/**
 */
std::string SectionContentTable::cellBGColorLatex(unsigned int style)
{
    if (cellIsInactive(style))
        return ColorBGLatexGray; 
    
    if (style & CellStyleBGColorRed)
        return ColorBGLatexRed;
    else if (style & CellStyleBGColorOrange)
        return ColorBGLatexOrange;
    else if (style & CellStyleBGColorGreen)
        return ColorBGLatexGreen;
    else if (style & CellStyleBGColorGray)
        return ColorBGLatexGray;
    else if (style & CellStyleBGColorYellow)
        return ColorBGLatexYellow;

    return "";
}

/**
 */
boost::optional<std::pair<std::string, std::string>> SectionContentTable::cellIconFn(const nlohmann::json& data)
{
    if (!data.is_string())
        return boost::optional<std::pair<std::string, std::string>>();

    QString icon_string;
    
    try
    {
        icon_string = QString::fromStdString(data.get<std::string>());
    }
    catch(...)
    {
        return boost::optional<std::pair<std::string, std::string>>();
    }

    if (icon_string.isEmpty())
        return boost::optional<std::pair<std::string, std::string>>();

    std::string icon_fn  = icon_string.toStdString();
    std::string icon_txt = "";

    if (icon_string.contains(';'))
    {
        auto parts = icon_string.split(';');
        if (parts.size() != 2)
            return boost::optional<std::pair<std::string, std::string>>();

        icon_fn  = parts.at(0).toStdString();
        icon_txt = parts.at(1).toStdString(); 
    }
    
    return std::make_pair(icon_fn, icon_txt);
}


/**
 */
boost::optional<bool> SectionContentTable::cellChecked(const nlohmann::json& data)
{
    if (!data.is_boolean())
        return boost::optional<bool>();

    bool check_state;

    try
    {
        check_state = data;
    }
    catch(...)
    {
        return boost::optional<bool>();
    }

    return check_state;
}

/**
 */
void SectionContentTable::cellFont(QFont& font, unsigned int style)
{
    font.setBold(style & CellStyleTextBold);
    font.setItalic(style & CellStyleTextItalic);
    font.setStrikeOut(style & CellStyleTextStrikeOut);
}

/**
 */
bool SectionContentTable::cellIsInactive(unsigned int style)
{
    return (style & CellStyleInactive) != 0;
}

/**
 */
bool SectionContentTable::cellShowsText(unsigned int style)
{
    return !cellShowsCheckBox(style) &&
           !cellShowsIcon(style);
}

/**
 */
bool SectionContentTable::cellShowsCheckBox(unsigned int style)
{
    return (style & CellStyleCheckable) != 0;
}

/**
 */
bool SectionContentTable::cellShowsIcon(unsigned int style)
{
    return (style & CellStyleIcon) != 0;
}

/**
 */
bool SectionContentTable::cellShowsSpecialFont(unsigned int style)
{
    return cellFontIsBold(style)   ||
           cellFontIsItalic(style) ||
           cellFontIsStrikeOut(style);
}

/**
 */
bool SectionContentTable::cellFontIsBold(unsigned int style)
{
    return (style & CellStyleTextBold) != 0;
}

/**
 */
bool SectionContentTable::cellFontIsItalic(unsigned int style)
{
    return (style & CellStyleTextItalic) != 0;
}

/**
 */
bool SectionContentTable::cellFontIsStrikeOut(unsigned int style)
{
    return (style & CellStyleTextStrikeOut) != 0;
}

/**
 */
std::string SectionContentTable::cellStyle2String(unsigned int style)
{
    std::string str;

    if (style & CellStyleCheckable)
        str += (str.empty() ? "" : " | ") + std::string("Checkable");
    if (style & CellStyleIcon)
        str += (str.empty() ? "" : " | ") + std::string("Icon");

    if (style & CellStyleTextBold)
        str += (str.empty() ? "" : " | ") + std::string("Bold");
    if (style & CellStyleTextItalic)
        str += (str.empty() ? "" : " | ") + std::string("Italic");
    if (style & CellStyleTextStrikeOut)
        str += (str.empty() ? "" : " | ") + std::string("StrikeOut");

    if (style & CellStyleTextColorRed)
        str += (str.empty() ? "" : " | ") + std::string("TextRed");
    if (style & CellStyleTextColorOrange)
        str += (str.empty() ? "" : " | ") + std::string("TextOrange");
    if (style & CellStyleTextColorGreen)
        str += (str.empty() ? "" : " | ") + std::string("TextGreen");
    if (style & CellStyleTextColorGray)
        str += (str.empty() ? "" : " | ") + std::string("TextGray");

    if (style & CellStyleBGColorRed)
        str += (str.empty() ? "" : " | ") + std::string("BGRed");
    if (style & CellStyleBGColorOrange)
        str += (str.empty() ? "" : " | ") + std::string("BGOrange");
    if (style & CellStyleBGColorGreen)
        str += (str.empty() ? "" : " | ") + std::string("BGGreen");
    if (style & CellStyleBGColorGray)
        str += (str.empty() ? "" : " | ") + std::string("BGGray");
    if (style & CellStyleBGColorYellow)
        str += (str.empty() ? "" : " | ") + std::string("BGYellow");

    return str;
}

/**
 */
QVariant SectionContentTable::data(const QModelIndex& index, int role) const
{
    if (!index.isValid())
        return QVariant();

    traced_assert(index.row() >= 0);
    traced_assert(index.row() < (int)rows_.size());
    traced_assert(index.column() >= 0);
    traced_assert(index.column() < (int)num_columns_);

    return data(index.row(), index.column(), role);
}

/**
 */
QVariant SectionContentTable::data(int row, int col, int role) const
{
    switch (role)
    {
        case Qt::DisplayRole:
        {
            logdbg << "display role: row " << row << " col " << col;

            auto style = cellStyle(row, col);

            if (cellShowsText(style))
                return qVariantFromJSON(rows_.at(row).at(col));

            return QVariant(); 
        }
        case Qt::BackgroundRole:
        {
            auto style = cellStyle(row, col);

            if (cellShowsText(style))
            {
                auto c = cellBGColor(style);
                if (c.has_value())
                    return QBrush(c.value());
            }

            return QVariant();
        }
        case Qt::ForegroundRole:
        {
            auto style = cellStyle(row, col);

            if (style != 0)
            {
                auto c = cellTextColor(style);
                if (c.has_value())
                    return QBrush(c.value());
            }

            //custom heuristics for evaluation
            //@TODO: configure tables accordingly in evaluation results
            if (cellShowsText(style) &&
                taskResult()->type() == task::TaskResultType::Evaluation)
            {
                const auto& data = rows_.at(row).at(col);

                if (data.is_string())
                {
                    auto txt = data.get<std::string>();

                    if (txt == "Passed")
                        return QBrush(ColorTextGreen);
                    else if (txt == "Failed")
                        return QBrush(ColorTextRed);
                }
                if (data.is_boolean())
                {
                    bool ok = data.get<bool>();

                    if (ok == true)
                        return QBrush(ColorTextGreen);
                    else if (ok == false)
                        return QBrush(ColorTextRed);
                }
            }

            return QVariant();
        }
        case CellIconRole:
        {
            auto style = cellStyle(row, col);

            if (cellShowsIcon(style))
            {
                const auto& j = rows_.at(row).at(col);
                auto fn = cellIconFn(j);
                if (fn.has_value())
                    return QString::fromStdString(fn->first);
            }

            return QVariant();
        }
        case Qt::CheckStateRole:
        {
            auto style = cellStyle(row, col);

            if (cellShowsCheckBox(style))
            {
                const auto& j = rows_.at(row).at(col);
                auto c = cellChecked(j);
                if (c.has_value())
                    return c.value() ? Qt::Checked : Qt::Unchecked;
            }

            return QVariant();
        }
        case Qt::FontRole:
        {
            auto style = cellStyle(row, col);

            if (cellShowsSpecialFont(style))
            {
                QFont f;
                cellFont(f, style);
                return f;
            }

            return QVariant();
        }
        case Qt::ToolTipRole:
        {
            if (show_tooltips_)
            {
                auto tResult = taskResult();
                if (tResult->hasCustomTooltip(this, (unsigned int)row, (unsigned int)col))
                {
                    // custom tooltips
                    auto ttip = tResult->customTooltip(this, (unsigned int)row, (unsigned int)col);
                    if (!ttip.empty())
                        return QString::fromStdString(ttip);
                }
                else
                {
                    // default tooltips
                    auto style = cellStyle(row, col);

                    if (cellShowsIcon(style))
                    {
                        auto fn = cellIconFn(rows_.at(row).at(col));
                        if (fn.has_value() && !fn.value().second.empty())
                            return QString::fromStdString(fn->second);
                    }
                }
            }

            return QVariant();
        }
        case CellStyleRole:
        {
            return cellStyle(row, col);
        }
        default:
        {
            return QVariant();
        }
    }

    return QVariant();
}

/**
 */
std::pair<Qt::ItemFlags, bool> SectionContentTable::flags(const QModelIndex &index) const
{
    if (!index.isValid())
        return std::make_pair(Qt::NoItemFlags, false);

    auto style = cellStyle(index.row(), index.column());

    if ((style & CellStyleInactive) == 0)
    {
        if (style & CellStyleCheckable)
            return std::make_pair(Qt::ItemIsUserCheckable, true);
    }

    return std::make_pair(Qt::NoItemFlags, true);
}

/**
 */
size_t SectionContentTable::numRows() const
{
    return rows_.size();
}

/**
 */
size_t SectionContentTable::numColumns() const
{
    return num_columns_;
}

/**
 */
const std::vector<std::string>& SectionContentTable::headings() const
{
    return headings_;
}

/**
 */
void SectionContentTable::setColumnGroup(const std::string& name, 
                                         const std::vector<int>& columns,
                                         bool enabled)
{
    traced_assert(!item_model_); //!no config of column groups after the table was shown or exported!

    auto& col_group = column_groups_[ name ];

    col_group                 = {};
    col_group.name            = name;
    col_group.columns         = columns;
    col_group.enabled         = enabled;
    col_group.enabled_on_init = enabled;
    
    updateGroupColumns();
}

/**
 */
void SectionContentTable::enableColumnGroup(const std::string& name,
                                            bool ok)
{
    auto& column_group = column_groups_.at(name);
    column_group.enabled = ok;

    updateGroupColumns();
}

/**
 */
bool SectionContentTable::hasColumnGroup(const std::string& name) const
{
    return column_groups_.count(name) > 0;
}

/**
 */
void SectionContentTable::updateGroupColumns(bool update_widget)
{
    for (const auto& cg : column_groups_)
        updateGroupColumns(cg.second, false);

    num_columns_proxy_ = 0;
    for (unsigned int c = 0; c < num_columns_; ++c)
        if (columnVisible(c))
            ++num_columns_proxy_;

    traced_assert(num_columns_proxy_ <= num_columns_);

    if (update_widget && item_model_)
        emit item_model_->columnVisibilityChangedSignal();
}

/**
 */
void SectionContentTable::updateGroupColumns(const TableColumnGroup& col_group,
                                             bool update_widget)
{
    for (auto col : col_group.columns)
    {
        auto& f = column_flags_.at((size_t)col);
        if (col_group.enabled)
            f &= ~ColumnHidden;
        else
            f |= ColumnHidden;
    }

    if (update_widget && item_model_)
        emit item_model_->columnVisibilityChangedSignal();
}

/**
 */
bool SectionContentTable::columnGroupEnabled(const std::string& name) const
{
    return column_groups_.at(name).enabled;
}

/**
 */
bool SectionContentTable::columnVisible(int column) const
{
    return (column_flags_.at((size_t)column) & ColumnHidden) == 0;
}

/**
 */
bool SectionContentTable::columnsHidden() const
{
    return num_columns_proxy_ < num_columns_;
}

/**
 */
bool SectionContentTable::hasReference (unsigned int row) const
{
    //obtain original data row
    unsigned int row_index = fromProxy(row);

    const auto& annotation = annotations_.at(row_index);

    return !annotation.section_link.empty();
}

/**
 */
std::string SectionContentTable::reference(unsigned int row) const
{
    //obtain original data row
    unsigned int row_index = fromProxy(row);

    const auto& annotation = annotations_.at(row_index);

    return annotation.section_link;
}

/**
 */
bool SectionContentTable::showUnused() const
{
    return show_unused_;
}

/**
 */
void SectionContentTable::showUnused(bool value)
{
    loginf << "value " << value;

    show_unused_ = value;

    //no proxy yet => it gets the state on creation
    if (!proxy_model_)
        return;

    //the shown table keeps its selection over the reset
    emit item_model_->showUnusedAboutToChangeSignal();

    item_model_->executeAndReset([ & ] () { proxy_model_->showUnused(value); });
}

/**
 */
void SectionContentTable::registerCallBack (const std::string& name, const std::function<void()>& func)
{
    traced_assert(func);
    traced_assert(!callback_map_.count(name));

    CallBack cb;
    cb.func = func;

    callback_map_.emplace(name, cb);
}

/**
 * Registers a callback which needs a file: the table widget asks for it (save dialog), calls func with
 * the path and shows a failure.
 */
void SectionContentTable::registerFileCallBack(const std::string& name,
                                               const FileRequest& request,
                                               const FileCallBack& func)
{
    traced_assert(func);
    traced_assert(!callback_map_.count(name));

    CallBack cb;
    cb.file      = request;
    cb.file_func = func;

    callback_map_.emplace(name, cb);
}

/**
 * Names of the callbacks in menu order.
 */
std::vector<std::string> SectionContentTable::callBackNames() const
{
    std::vector<std::string> names;
    names.reserve(callback_map_.size());

    for (const auto& [ name, cb ] : callback_map_)
        names.push_back(name);

    return names;
}

/**
 * Returns the file a callback needs, nullptr for a plain callback.
 */
const SectionContentTable::FileRequest* SectionContentTable::callBackFileRequest(const std::string& name) const
{
    const auto& cb = callback_map_.at(name);

    return cb.file.has_value() ? &cb.file.value() : nullptr;
}

/**
 */
void SectionContentTable::executeCallback(const std::string& name)
{
    traced_assert(callback_map_.count(name));

    const auto& cb = callback_map_.at(name);
    traced_assert(cb.func);

    cb.func();
}

/**
 */
Result SectionContentTable::executeFileCallback(const std::string& name, const std::string& path)
{
    traced_assert(callback_map_.count(name));

    const auto& cb = callback_map_.at(name);
    traced_assert(cb.file_func);

    return cb.file_func(path);
}

/**
 */
bool SectionContentTable::clicked(unsigned int row)
{
    const auto& annotation = annotations_.at(row);

    //always trigger a blocked load (to regain focus later on)
    const bool BlockedReload = true;

    bool reload_triggered = false;

    //generate on-demand viewable?
    if (annotation.on_demand)
    {
        //only show on demand figure if result is not locked
        if (!taskResult()->isLocked())
        {
            SectionContentViewable viewable;
            bool ok = taskResult()->loadOnDemandViewable(*this, viewable, annotation.index, row);

            if (ok)
            {
                {
                    BusyScope busy(taskResult()->taskManager().appState());

                    auto content = viewable.viewable_func();
                    report_->setCurrentViewable(*content, BlockedReload);

                    reload_triggered = true;
                }
            }
            else
            {
                report_->unsetCurrentViewable();
                logerr << "on-demand viewable could not be retrieved";
            }
        }

        return reload_triggered;
    }

    //obtain figure from annotation
    bool has_valid_link = false;
    SectionContentFigure* figure = nullptr;

    if (annotation.figure_id.has_value())
    {
        loginf << "index has associated figure viewable via id " << annotation.figure_id.value();
        has_valid_link = true;

        //figure from content in parent section
        auto c = parentSection()->retrieveContent(annotation.figure_id.value(), true);
        figure = dynamic_cast<SectionContentFigure*>(c.get());
    }
    else if (!annotation.section_link.empty() && !annotation.section_figure.empty())
    {
        loginf << "index has associated linked viewable via" 
               << " section '" << annotation.section_link << "'"
               << " figure '" << annotation.section_figure << "'";
        has_valid_link = true;

        //figure from section link + figure name
        auto& section = report_->getSection(annotation.section_link);

        if (section.hasFigure(annotation.section_figure))
            figure = &section.getFigure(annotation.section_figure);
    }

    //valid figure link found?
    if (has_valid_link)
    {
        if (figure)
        {
            // if (result_ptrs_.at(row_index)->viewableDataReady())
            // {
            //     //view data ready, just get it
            //     viewable = result_ptrs_.at(row_index)->viewableData(*this, annotations_.at(row_index));
            // }
            // else
            // {
            //     //recompute async and show wait dialog, this may take a while...
            //     auto func = [ & ] (const AsyncTaskState& state, AsyncTaskProgressWrapper& progress)
            //     {
            //         viewable = result_ptrs_.at(row_index)->viewableData(*this, annotations_.at(row_index));
            //         return Result::succeeded();
            //     };

            //     AsyncFuncTask task(func, "Updating Contents", "Updating contents...", false);
            //     task.runAsyncDialog();
            // }

            //show viewable (will now recompute internally if needed)
            //              (might get canceled if the figure is locked)
            {
                BusyScope busy(taskResult()->taskManager().appState());

                reload_triggered = figure->view(BlockedReload);
            }
        }
        else
        {
            logerr << "figure could not be retrieved";
        }
    }

    return reload_triggered;
}

/**
 */
void SectionContentTable::doubleClicked(unsigned int row)
{
    const auto& annotation = annotations_.at(row);

    //link to other section stored in row?
    if (!annotation.section_link.empty())
    {
        loginf << "index has associated reference '"
               << annotation.section_link << "'";

        //jump to row link
        report_->setCurrentSection(annotation.section_link);
    }
    else
    {
        loginf << "index has no associated reference";
    }
}

/**
 * Start folder of file dialogs.
 */
std::string SectionContentTable::lastUsedPath()
{
    return taskResult()->taskManager().appState().lastUsedPath();
}

/**
 */
void SectionContentTable::toggleShowUnused()
{
    showUnused(!show_unused_);
}

namespace
{
    std::string quoteCSV(const std::string& val)
    {
        if (val.find('"') != std::string::npos ||
            val.find(';') != std::string::npos ||
            val.find('\n') != std::string::npos)
        {
            std::string escaped = val;
            size_t pos = 0;
            while ((pos = escaped.find('"', pos)) != std::string::npos)
            {
                escaped.insert(pos, 1, '"');
                pos += 2;
            }
            return "\"" + escaped + "\"";
        }
        return val;
    };

    /// values as one CSV line, semicolon separated
    std::string csvLine(const std::vector<std::string>& values)
    {
        std::string line;

        for (size_t i = 0; i < values.size(); ++i)
        {
            if (i > 0)
                line += ";";

            line += quoteCSV(values[ i ]);
        }

        return line + "\n";
    }
}

/**
 * All shown rows as CSV text (semicolon separated) with the headings, in the shown order.
 */
std::string SectionContentTable::csvText() const
{
    std::string csv = csvLine(proxyHeadings());

    unsigned int num_rows = numProxyRows();

    for (unsigned int row = 0; row < num_rows; ++row)
        csv += rowCSV(row, false);

    return csv;
}

/**
 * A shown row as CSV text (semicolon separated), optionally with the headings.
 */
std::string SectionContentTable::rowCSV(unsigned int proxy_row, bool export_headings) const
{
    if (proxy_row >= numProxyRows())
        return {};

    std::string csv;

    if (export_headings)
        csv += csvLine(proxyHeadings());

    nlohmann::json row_data = exportProxyContent(proxy_row, ReportExportMode::CSV);
    traced_assert(row_data.is_array());
    traced_assert(row_data.size() == numProxyColumns());

    std::vector<std::string> values;
    values.reserve(row_data.size());

    for (const auto& d : row_data)
    {
        traced_assert(d.is_string());
        values.push_back(d.get<std::string>());
    }

    csv += csvLine(values);

    return csv;
}

/**
 */
void SectionContentTable::toJSON_impl(nlohmann::json& j) const
{
    fillJSON(j, false);
}

/**
 * Serializes to JSON text. The rows are the bulk of a table and are already JSON values,
 * so they are moved into the temporary tree instead of deep-copied, and moved back
 * afterwards. The table keeps its data, the copy is avoided.
 */
void SectionContentTable::toJSONText(std::string& str) const
{
    nlohmann::json j;

    auto restore_rows = [ & ] ()
    {
        auto it = j.find(FieldRows);
        if (it != j.end() && it->is_array())
            rows_ = std::move(it->get_ref<nlohmann::json::array_t&>());
    };

    try
    {
        fillCommonJSON(j);
        fillJSON(j, true);

        str = j.dump();
    }
    catch (...)
    {
        restore_rows();
        throw;
    }

    restore_rows();
}

/**
 */
void SectionContentTable::fillJSON(nlohmann::json& j, bool move_rows) const
{
    //call base
    SectionContent::toJSON_impl(j);

    j[ FieldHeadings      ] = headings_;
    j[ FieldSortable      ] = sortable_;
    j[ FieldSortColumn    ] = sort_column_;
    j[ FieldSortOrder     ] = sort_order_ == Qt::AscendingOrder ? "ascending" : "descending";
    j[ FieldRows          ] = std::vector<nlohmann::json>();
    j[ FieldAnnotations   ] = nlohmann::json::array();
    j[ FieldColumnStyles  ] = column_styles_;
    j[ FieldCellStyles    ] = cell_styles_;
    j[ FieldShowTooltips  ] = show_tooltips_;

    if (max_row_count_.has_value())
        j[ FieldMaxRowCount ] = max_row_count_.value();

    //write column groups
    auto j_col_groups = nlohmann::json::array();
    for (const auto& col_group : column_groups_)
    {
        nlohmann::json j_group;

        j_group[ FieldColGroupName          ] = col_group.second.name;
        j_group[ FieldColGroupColumns       ] = col_group.second.columns;
        j_group[ FieldColGroupEnabledOnInit ] = col_group.second.enabled_on_init;

        j_col_groups.push_back(j_group);
    }
    j[ FieldColumnGroups ] = j_col_groups;

    //write content only if not on demand
    if (!isOnDemand())
    {
        //write rows, moved when the tree is only used to produce text
        if (move_rows)
            j[ FieldRows ] = std::move(rows_);
        else
            j[ FieldRows ] = rows_;

        //write annotations
        nlohmann::json j_annos = nlohmann::json::array();

        for (const auto& a : annotations_)
        {
            nlohmann::json j_anno;

            if (a.figure_id.has_value())
                j_anno[ FieldAnnoFigureID ] = a.figure_id.value();

            j_anno[ FieldAnnoSectionLink   ] = a.section_link;
            j_anno[ FieldAnnoSectionFigure ] = a.section_figure;
            j_anno[ FieldAnnoOnDemand      ] = a.on_demand;
            j_anno[ FieldAnnoStyle         ] = a.style;

            j_annos.push_back(j_anno);
        }

        j[ FieldAnnotations ] = j_annos;
    }
}

/**
 */
bool SectionContentTable::fromJSON_impl(const nlohmann::json& j)
{
    //call base
    if (!SectionContent::fromJSON_impl(j))
        return false;
    
    if (!j.is_object()                 ||
        !j.contains(FieldHeadings)     ||
        !j.contains(FieldSortable)     ||
        !j.contains(FieldSortColumn)   ||
        !j.contains(FieldSortOrder)    ||
        !j.contains(FieldRows)         ||
        !j.contains(FieldAnnotations)  ||
        !j.contains(FieldColumnStyles) ||
        !j.contains(FieldCellStyles)   ||
        !j.contains(FieldShowTooltips))
    {
        logerr << "section content table does not obtain needed fields";
        return false;
    }

    headings_      = j[ FieldHeadings     ].get<std::vector<std::string>>();
    column_styles_ = j[ FieldColumnStyles ].get<std::vector<unsigned int>>();
    sortable_      = j[ FieldSortable     ];
    sort_column_   = j[ FieldSortColumn   ];
    show_tooltips_ = j[ FieldShowTooltips ];

    std::string sort_order = j[ FieldSortOrder ];
    sort_order_ = sort_order == "ascending" ? Qt::AscendingOrder : Qt::DescendingOrder;

    if (j.contains(FieldMaxRowCount))
    {
        int v = j[ FieldMaxRowCount ];
        max_row_count_ = v;
    }

    if (j.contains(FieldColumnGroups))
    {
        //read in defined column groups
        const auto& j_col_groups = j[ FieldColumnGroups ];
        if (!j_col_groups.is_array())
        {
            logerr << "could not read column groups";
            return false;
        }

        for (const auto& j_col_group : j_col_groups)
        {
            if (!j_col_group.is_object() ||
                !j_col_group.contains(FieldColGroupName)    ||
                !j_col_group.contains(FieldColGroupColumns) ||
                !j_col_group.contains(FieldColGroupEnabledOnInit))
            {
                logerr << "could not read column group";
                return false;
            }

            TableColumnGroup col_group;
            col_group.name            = j_col_group[ FieldColGroupName          ];
            col_group.columns         = j_col_group[ FieldColGroupColumns       ].get<std::vector<int>>();
            col_group.enabled_on_init = j_col_group[ FieldColGroupEnabledOnInit ];
            col_group.enabled         = col_group.enabled_on_init;

            column_groups_[ col_group.name ] = col_group;
        }
    }

    num_columns_       = headings_.size();
    num_columns_proxy_ = headings_.size();

    //@TODO: maybe serialize these flags in the future
    column_flags_.assign(num_columns_, 0);

    rows_ = j[ FieldRows ].get<std::vector<nlohmann::json>>();

    auto& j_annos = j[ FieldAnnotations ];
    if (!j_annos.is_array() || j_annos.size() != rows_.size())
    {
        logerr << "annotation array invalid";
        return false;
    }

    for (const auto& j_anno : j_annos)
    {
        if (!j_anno.contains(FieldAnnoSectionLink)   ||
            !j_anno.contains(FieldAnnoSectionFigure) ||
            !j_anno.contains(FieldAnnoOnDemand)      ||
            !j_anno.contains(FieldAnnoStyle))
        {
            logerr << "could not read annotation";
            return false;
        }

        RowAnnotation anno;
        anno.section_link   = j_anno[ FieldAnnoSectionLink   ];
        anno.section_figure = j_anno[ FieldAnnoSectionFigure ];
        anno.on_demand      = j_anno[ FieldAnnoOnDemand      ];
        anno.style          = j_anno[ FieldAnnoStyle         ];

        if (j_anno.contains(FieldAnnoFigureID))
        {
            unsigned int id = j_anno[ FieldAnnoFigureID ];
            anno.figure_id = id;
        }

        annotations_.push_back(anno);
    }

    cell_styles_ = j[ FieldCellStyles ].get<CellStyles>();

    traced_assert(rows_.size() == annotations_.size());
    traced_assert(num_columns_ == column_styles_.size());

    //run some updates
    updateGroupColumns();

    return true;
}

/**
 */
Result SectionContentTable::toJSONDocument_impl(nlohmann::json& j,
                                                const std::string* resource_dir,
                                                ReportExportMode export_style) const
{
    //call base
    auto r = SectionContent::toJSONDocument_impl(j, resource_dir, export_style);
    if (!r.ok())
        return r;

    bool write_to_file = (ReportExporter::TableMaxRows    >= 0 && numProxyRows()    > (size_t)ReportExporter::TableMaxRows   ) ||
                         (ReportExporter::TableMaxColumns >= 0 && numProxyColumns() > (size_t)ReportExporter::TableMaxColumns);

    auto data = exportProxyContent(export_style);
    if (!data.has_value())
        return Result::failed("Could not prepare content '" + name() + "' for export");

    if (resource_dir && write_to_file)
    {
        auto res = prepareResource(*resource_dir, ResourceDir::Tables);
        if (!res.ok())
            return res;

        nlohmann::json j_ext;
        j_ext[ FieldDocColumns ] = proxyHeadings();
        j_ext[ FieldDocData    ] = data.value();

        std::ofstream of(res.result().path);
        if (!of.is_open())
            return Result::failed("Could not store resource for content '" + name() + "'");

        of << j_ext.dump(4);
        if (!of)
            return Result::failed("Could not store resource for content '" + name() + "'");

        of.close();

        j[ FieldDocPath ] = res.result().link;
    }
    else
    {
        j[ FieldDocColumns ] = proxyHeadings();
        j[ FieldDocData    ] = data.value();
    }

    return Result::succeeded();
}

/**
 * View state of the table itself (sorting, show unused, column groups), written without a widget. The state of
 * a shown table widget (scroll positions, selection) is kept by the report UI.
 */
nlohmann::json SectionContentTable::jsonConfig() const
{
    //the user's sorting is held by the proxy, without one the default sorting applies
    int           sort_column = sortable_ ? (int)sort_column_ : -1;
    Qt::SortOrder sort_order  = sort_order_;

    if (proxy_model_)
    {
        sort_column = proxy_model_->sortColumn();
        sort_order  = proxy_model_->sortOrder();
    }

    nlohmann::json j;

    j[ FieldSortOrder        ] = (sort_order == Qt::AscendingOrder ? "ascending" : "descending");
    j[ FieldSortColumn       ] = sort_column;
    j[ FieldConfigShowUnused ] = show_unused_;

    if (!column_groups_.empty())
    {
        std::vector<bool> col_group_states;
        col_group_states.reserve(column_groups_.size());

        for (const auto& [ name, col_group ] : column_groups_)
            col_group_states.push_back(col_group.enabled);

        j[ FieldConfigColGroupStates ] = col_group_states;
    }

    return j;
}

/**
 * Restores the view state of the table written by jsonConfig(), without a widget.
 */
bool SectionContentTable::configure(const nlohmann::json& j)
{
    if (!j.contains(FieldSortOrder) ||
        !j.contains(FieldSortColumn))
        return false;

    //first, the sorting refers to the shown rows. optional, older configs lack it.
    if (j.contains(FieldConfigShowUnused))
    {
        bool show_unused = j[ FieldConfigShowUnused ].get<bool>();
        if (show_unused != show_unused_)
            showUnused(show_unused);
    }

    int           sort_column    = j[ FieldSortColumn ];
    std::string   sort_order_str = j[ FieldSortOrder ];
    Qt::SortOrder sort_order     = (sort_order_str == "ascending" ? Qt::AscendingOrder : Qt::DescendingOrder);

    bool valid_sorting = sort_column >= 0 && sort_column < (int)num_columns_;
    proxyModel()->sort(valid_sorting ? sort_column : -1, sort_order);

    //column groups, in the order of jsonConfig()
    if (j.contains(FieldConfigColGroupStates) && j.at(FieldConfigColGroupStates).is_array())
    {
        const auto& states = j.at(FieldConfigColGroupStates);

        if (states.size() != column_groups_.size())
            return false;

        size_t i = 0;
        for (const auto& [ name, col_group ] : column_groups_)
            enableColumnGroup(name, states.at(i++).get<bool>());
    }

    return true;
}

/**
 * Exports a table cell to a certain format and returns it as a json object.
 * Main method for preparing cell data for export.
 * Allows fine-grained adjustments for specific export types,
 * e.g. generation of latex special statements.
 */
nlohmann::json SectionContentTable::exportContent(unsigned int row, 
                                                  unsigned int col,
                                                  ReportExportMode mode,
                                                  bool* ok) const
{
    if (ok)
        *ok = false;

    nlohmann::json j = rows_[ row ][ col ];

    auto style = cellStyle((int)row, (int)col);

    //@TODO: hack
    if (j.is_string() && j.get<std::string>() == "Passed")
        style |= CellStyleTextColorGreen;
    if (j.is_string() && j.get<std::string>() == "Failed")
        style |= CellStyleTextColorRed;

    if (mode == ReportExportMode::Latex || 
        mode == ReportExportMode::LatexPDF)
    {
        std::string s;

        //cell export for latex
        if (SectionContentTable::cellShowsIcon(style))
        {
            // generate latex icon
            auto fn = SectionContentTable::cellIconFn(j);
            if (!fn.has_value())
                return {};

            // check if icon exists
            auto path = Utils::Files::getIconFilepath(fn.value().first, false);
            if (!Utils::Files::fileExists(path))
                return {};
            
            s = "\\includegraphics[width=" + std::to_string(LatexIconWidth_cm) + "cm]{" + fn.value().first + "}";
        }
        else if (cellShowsCheckBox(style))
        {
            // replace check state information with strings
            auto c = cellChecked(j);
            if (!c.has_value())
                return {};
            
            s = c.value() ? "Yes" : "No";
        }
        else
        {
            // default latex export => convert displayed data to latex string
            s = Utils::String::latexString(data((int)row, (int)col, Qt::DisplayRole).toString().toStdString());
        }

        // further format generated string depending on style flags

        //handle special fonts
        if (cellFontIsBold(style))
            s = "\\textbf{" + s + "}";
        else if (cellFontIsItalic(style))
            s = "\\textit{" + s + "}";
        //@TODO: strikeout text needs special latex package

        //handle section links
        const auto& slink = annotations_[ row ].section_link;
        if (!slink.empty() && col == latex_ref_column_)
        {
            // \hyperref[sec:marker2]{SecondSection}
            s = "\\hyperref[sec:" + slink + "]{" + s + "}";
        }

        //handle text coloring
        auto col_txt = cellTextColorLatex(style);
        if (!col_txt.empty())
            s = "\\textcolor{" + col_txt + "}{" + s + "}";

        //handle cell coloring
        auto col_bg = cellBGColorLatex(style);
        if (!col_bg.empty())
            s = "\\cellcolor{" + col_bg + "}" + s;

        j = s;
    }
    else if (mode == ReportExportMode::JSONFile ||
             mode == ReportExportMode::JSONBlob)
    {
        //cell export for json
        if (SectionContentTable::cellShowsIcon(style))
        {
            // replace internal icon information with replacement texts
            auto fn = SectionContentTable::cellIconFn(j);
            if (!fn.has_value())
                return {};

            j = fn.value().second;
        }
        else if (cellShowsCheckBox(style))
        {
            // replace check state information with strings
            auto c = cellChecked(j);
            if (!c.has_value())
                return {};

            j = c.value() ? "Yes" : "No";
        }

        //else = just return data directly as json
    }
    else if (mode == ReportExportMode::DOCX)
    {
        // cell export for docx - plain text, styling applied separately via cellStyle()
        std::string s;

        if (SectionContentTable::cellShowsIcon(style))
        {
            auto fn = SectionContentTable::cellIconFn(j);
            if (!fn.has_value())
                return {};

            s = fn.value().second;
        }
        else if (cellShowsCheckBox(style))
        {
            auto c = cellChecked(j);
            if (!c.has_value())
                return {};

            s = c.value() ? "Yes" : "No";
        }
        else
        {
            s = data((int)row, (int)col, Qt::DisplayRole).toString().toStdString();
        }

        j = s;
    }
    else
    {
        std::string s;

        //cell export for csv / default
        if (SectionContentTable::cellShowsIcon(style))
        {
            // replace internal icon information with replacement texts
            auto fn = SectionContentTable::cellIconFn(j);
            if (!fn.has_value())
                return {};

            s = fn.value().second;
        }
        else if (cellShowsCheckBox(style))
        {
            // replace check state information with strings
            auto c = cellChecked(j);
            if (!c.has_value())
                return {};
            
            s = c.value() ? "Yes" : "No";
        }
        else
        {
            // default text export => convert displayed data to string
            s = data((int)row, (int)col, Qt::DisplayRole).toString().toStdString();
        }

        j = s;
    }

    if (ok)
        *ok = true;

    return j;
}

/**
 */
nlohmann::json SectionContentTable::exportContent(unsigned int row,
                                                  ReportExportMode mode) const
{
    auto j_row = nlohmann::json::array();

    bool ok;
    for (unsigned int col = 0; col < num_columns_; ++col)
    {
        auto j_cell = exportContent(row, col, mode, &ok);
        if (!ok)
            return nlohmann::json();

        j_row.push_back(j_cell);
    }

    return j_row;
}

/**
 */
boost::optional<std::vector<nlohmann::json>> SectionContentTable::exportContent(ReportExportMode mode) const
{
    std::vector<nlohmann::json> data;

    size_t n = numRows();
    data.reserve(n);

    for (size_t r = 0; r < rows_.size(); ++r)
    {
        auto j_row = exportContent(r, mode);
        if (j_row.is_null())
            return boost::optional<std::vector<nlohmann::json>>();

        traced_assert(j_row.is_array());

        data.push_back(j_row);
    }

    return data;
}

/**
 */
nlohmann::json SectionContentTable::exportProxyContent(unsigned int row, 
                                                       unsigned int col,
                                                       ReportExportMode mode,
                                                       bool* ok) const
{
    auto proxy_model = proxyModel();

    auto index = proxy_model->index(row, col);
    traced_assert(index.isValid());

    auto index_src = proxy_model->mapToSource(index);
    traced_assert(index_src.isValid());

    return exportContent(index_src.row(), index_src.column(), mode, ok);
}

/**
 */
nlohmann::json SectionContentTable::exportProxyContent(unsigned int row,
                                                       ReportExportMode mode) const
{
    traced_assert(row >= 0);
    traced_assert(row < numProxyRows());
    traced_assert(row < numRows());

    auto j_row = nlohmann::json::array();

    bool cols_hidden = columnsHidden();

    bool ok;
    for (unsigned int col = 0; col < num_columns_; ++col)
    {
        if (cols_hidden && !columnVisible(col))
            continue;

        auto j_cell = exportProxyContent(row, col, mode, &ok);
        if (!ok)
        {
            return nlohmann::json();
        }

        j_row.push_back(j_cell);
    }

    return j_row;
}

/**
 */
boost::optional<std::vector<nlohmann::json>> SectionContentTable::exportProxyContent(ReportExportMode mode) const
{
    auto num_rows = numProxyRows();
    
    std::vector<nlohmann::json> data;
    data.reserve(num_rows);

    for (unsigned int r = 0; r < num_rows; ++r)
    {
        auto j_row = exportProxyContent(r, mode);
        if (j_row.is_null())
            return boost::optional<std::vector<nlohmann::json>>();

        traced_assert(j_row.is_array());

        data.push_back(j_row);
    }

    return data;
}

/**
 */
unsigned int SectionContentTable::numProxyRows() const
{
    return proxyModel()->rowCount();
}

/**
 */
unsigned int SectionContentTable::numProxyColumns () const
{
    return num_columns_proxy_;
}

/**
 */
std::vector<std::string> SectionContentTable::proxyHeadings() const
{
    if (column_groups_.empty())
        return headings();

    std::vector<std::string> proxy_headings;
    proxy_headings.reserve(numProxyColumns());

    int nc = numColumns();
    for (int i = 0; i < nc; ++i)
        if (columnVisible(i))
            proxy_headings.push_back(headings_[ i ]);

    traced_assert(proxy_headings.size() == numProxyColumns());

    return proxy_headings;
}

/***************************************************************************************************
 * TableQSortFilterProxyModel
 ***************************************************************************************************/

/**
 */
bool TableQSortFilterProxyModel::filterAcceptsRow(int source_row, const QModelIndex& source_parent) const
{
    if (show_unused_)
        return true;

    QModelIndex index = sourceModel()->index(source_row, 0, source_parent);
    unsigned int style = sourceModel()->data(index, SectionContentTable::CellStyleRole).toUInt();

    return !SectionContentTable::cellIsInactive(style);
}

namespace
{
    /**
     * Value comparison of QSortFilterProxyModel::lessThan() (Qt5 QAbstractItemModelPrivate::isVariantLessThan(),
     * private API): invalid values last, numbers numerically, all others as strings.
     */
    bool variantLessThan(const QVariant& left,
                         const QVariant& right,
                         Qt::CaseSensitivity cs,
                         bool locale_aware)
    {
        if (left.userType() == QMetaType::UnknownType)
            return false;
        if (right.userType() == QMetaType::UnknownType)
            return true;

        switch (left.userType())
        {
            case QMetaType::Int:       return left.toInt()       < right.toInt();
            case QMetaType::UInt:      return left.toUInt()      < right.toUInt();
            case QMetaType::LongLong:  return left.toLongLong()  < right.toLongLong();
            case QMetaType::ULongLong: return left.toULongLong() < right.toULongLong();
            case QMetaType::Float:     return left.toFloat()     < right.toFloat();
            case QMetaType::Double:    return left.toDouble()    < right.toDouble();
            case QMetaType::QChar:     return left.toChar()      < right.toChar();
            default:
                break;
        }

        if (locale_aware)
            return left.toString().localeAwareCompare(right.toString()) < 0;

        return left.toString().compare(right.toString(), cs) < 0;
    }
}

/**
 * Compares the values like QSortFilterProxyModel, equal values by source row. The source rows are
 * ascending in both sort orders: a descending sort calls lessThan(right, left).
 */
bool TableQSortFilterProxyModel::lessThan(const QModelIndex& source_left, const QModelIndex& source_right) const
{
    //each value is fetched once, the conversion from json is the costly part
    const QVariant left  = sourceModel()->data(source_left,  sortRole());
    const QVariant right = sourceModel()->data(source_right, sortRole());

    const Qt::CaseSensitivity cs           = sortCaseSensitivity();
    const bool                locale_aware = isSortLocaleAware();

    if (variantLessThan(left, right, cs, locale_aware))
        return true;
    if (variantLessThan(right, left, cs, locale_aware))
        return false;

    return sortOrder() == Qt::AscendingOrder ? source_left.row() < source_right.row()
                                             : source_left.row() > source_right.row();
}

/***************************************************************************************************
 * SectionContentTableModel
 ***************************************************************************************************/

/**
 */
SectionContentTableModel::SectionContentTableModel(SectionContentTable* content_table, QObject* parent)
:   QAbstractItemModel(parent)
,   content_table_    (content_table)
{
    traced_assert(content_table_);
}

/**
 */
QVariant SectionContentTableModel::data(const QModelIndex& index, int role) const
{
    return content_table_->data(index, role);
}

/**
 */
QVariant SectionContentTableModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation == Qt::Horizontal && role == Qt::DisplayRole)
    {
        traced_assert(section < (int)content_table_->numColumns());
        return content_table_->headings().at(section).c_str();
    }

    return QVariant();
}

/**
 */
QModelIndex SectionContentTableModel::index(int row, int column, const QModelIndex& parent) const
{
    return createIndex(row, column);
}

/**
 */
int SectionContentTableModel::rowCount(const QModelIndex& parent) const
{
    return (int)content_table_->numRows();
}

/**
 */
int SectionContentTableModel::columnCount(const QModelIndex& parent) const
{
    return (int)content_table_->numColumns();
}

/**
 */
QModelIndex SectionContentTableModel::parent(const QModelIndex& index) const
{
    return QModelIndex();
}

/**
 */
Qt::ItemFlags SectionContentTableModel::flags(const QModelIndex &index) const
{
    if (!index.isValid())
        return Qt::NoItemFlags;

    //combine default flags with provided ones
    auto fc = content_table_->flags(index);
    auto f  = QAbstractItemModel::flags(index);
    f |= fc.first;

    //disable item?
    if (!fc.second)
        f &= ~Qt::ItemIsEnabled;

    return f;
}

/**
 */
bool SectionContentTableModel::canFetchMore(const QModelIndex &parent) const
{
    return content_table_->isOnDemand() && !content_table_->isComplete();
}

/**
 */
void SectionContentTableModel::fetchMore(const QModelIndex &parent)
{
    if (!content_table_->isLoading())
        content_table_->loadOnDemandIfNeeded();
}

/**
 */
void SectionContentTableModel::executeAndReset(const std::function<void()>& func)
{
    if (!func)
        return;

    beginResetModel();

    func();

    endResetModel();
}

}

