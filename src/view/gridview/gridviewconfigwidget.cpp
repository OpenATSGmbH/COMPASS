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

#include "gridviewconfigwidget.h"
#include "appstate.h"
#include "gridviewwidget.h"
#include "gridviewmodel.h"
#include "gridviewrenderwidget.h"
#include "gridview.h"

#include "geotiff.h"

#include "viewvariable.h"

#include "logger.h"
#include "ui_test_common.h"

#include "global.h"

#include "viewmanager.h"
#include "viewdeckmanager.h"
#include "viewpointgenerator.h"
#include "geotiff.h"
#include "colormap_defs.h"
#include "metavariable.h"
#include "dbcontent.h"

#include "variableselectionwidget.h"
#include "geoimagesink.h"

#include "colorscaleselection.h"
#include "propertyvalueedit.h"

#include "dbcontentlayer.h"
#include "viewlayerpanelwidget.h"
#include "colormodelabel.h"
#include "viewlayertreemodel.h"
#include "annotationsrootitem.h"

#include <QCheckBox>
#include <QComboBox>
#include <QLineEdit>
#include <QSpinBox>
#include <QPushButton>
#include <QToolButton>
#include <QMessageBox>
#include <QMenu>
#include <QFormLayout>
#include <QFileDialog>
#include <QHeaderView>
#include <QLabel>
#include <QTreeView>

using namespace Utils;
using namespace dbContent;

/**
*/
GridViewConfigWidget::GridViewConfigWidget(GridViewWidget* view_widget,
                                           QWidget* parent)
:   VariableViewConfigWidget(view_widget, view_widget->getView(), parent)
{
    view_          = view_widget->getView();
    render_widget_ = view_widget->renderWidget();
    traced_assert(view_);

    auto config_layout = configLayout();

    QFormLayout* layout = new QFormLayout;
    config_layout->addLayout(layout);

    value_type_combo_ = new QComboBox;
    for (int i = 0; i < grid2d::NumValueTypes; ++i)
        value_type_combo_->addItem(QString::fromStdString(grid2d::valueTypeToString((grid2d::ValueType)i)), QVariant(i));

    UI_TEST_OBJ_NAME(value_type_combo_, "value_type");

    connect(value_type_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &GridViewConfigWidget::valueTypeChanged);

    value_type_placeh_label_ = new QLabel("-");
    value_type_placeh_label_->setVisible(false);

    QHBoxLayout* value_type_layout = new QHBoxLayout;
    value_type_layout->setContentsMargins(0, 0, 0, 0);
    value_type_layout->setSpacing(0);
    value_type_layout->addWidget(value_type_combo_);
    value_type_layout->addWidget(value_type_placeh_label_);

    layout->addRow("Value Type:", value_type_layout);

    grid_resolution_box_ = new QSpinBox;
    grid_resolution_box_->setMinimum(1); // maximum set in updateConfig
    grid_resolution_box_->setKeyboardTracking(false);

    UI_TEST_OBJ_NAME(grid_resolution_box_, "grid_resolution");

    connect(grid_resolution_box_, QOverload<int>::of(&QSpinBox::valueChanged), this, &GridViewConfigWidget::gridResolutionChanged);

    grid_resolution_placeh_label_ = new QLabel("-");
    grid_resolution_placeh_label_->setVisible(false);   

    QHBoxLayout* grid_resolution_layout = new QHBoxLayout;
    grid_resolution_layout->setContentsMargins(0, 0, 0, 0);
    grid_resolution_layout->setSpacing(0);
    grid_resolution_layout->addWidget(grid_resolution_box_);
    grid_resolution_layout->addWidget(grid_resolution_placeh_label_);

    layout->addRow("Grid Resolution:", grid_resolution_layout);

    color_selection_ = new ColorScaleSelection;

    UI_TEST_OBJ_NAME(color_selection_, "color_scale");

    connect(color_selection_, &ColorScaleSelection::scaleChanged, this, &GridViewConfigWidget::colorScaleChanged);

    layout->addRow("Color Scale:", color_selection_);

    color_steps_box_ = new QSpinBox;
    color_steps_box_->setMinimum(2);
    color_steps_box_->setMaximum(32);
    color_steps_box_->setKeyboardTracking(false);

    UI_TEST_OBJ_NAME(color_steps_box_, "color_steps");

    connect(color_steps_box_, QOverload<int>::of(&QSpinBox::valueChanged), this, &GridViewConfigWidget::colorStepsChanged);

    layout->addRow("Color Steps:", color_steps_box_);

    color_log_check_ = new QCheckBox;
    color_log_check_->setToolTip("Map the values to the colors on a logarithmic scale");

    UI_TEST_OBJ_NAME(color_log_check_, "color_log_scale");

    connect(color_log_check_, &QCheckBox::clicked, this, &GridViewConfigWidget::colorLogScaleChanged);

    layout->addRow("Logarithmic Scale:", color_log_check_);

    color_value_min_box_ = new PropertyValueEdit();
    reset_min_button_    = new QPushButton("Reset");
    reset_min_button_->setVisible(false); //@TODO

    UI_TEST_OBJ_NAME(color_value_min_box_, "color_min");

    QHBoxLayout* layout_color_min = new QHBoxLayout;
    layout_color_min->setContentsMargins(0, 0, 0, 0);
    layout_color_min->setSpacing(0);

    layout_color_min->addWidget(color_value_min_box_);
    layout_color_min->addWidget(reset_min_button_);

    connect(color_value_min_box_, &PropertyValueEdit::valueEdited, this, &GridViewConfigWidget::minValueChanged);

    layout->addRow("Color Min. Value:", layout_color_min);

    color_value_max_box_ = new PropertyValueEdit();
    reset_max_button_    = new QPushButton("Reset");
    reset_max_button_->setVisible(false); //@TODO

    UI_TEST_OBJ_NAME(color_value_max_box_, "color_max");

    QHBoxLayout* layout_color_max = new QHBoxLayout;
    layout_color_max->setContentsMargins(0, 0, 0, 0);
    layout_color_max->setSpacing(0);

    layout_color_max->addWidget(color_value_max_box_);
    layout_color_max->addWidget(reset_max_button_);

    connect(color_value_max_box_, &PropertyValueEdit::valueEdited, this, &GridViewConfigWidget::maxValueChanged);

    layout->addRow("Color Max. Value:", layout_color_max);

    selection_style_combo_ = new QComboBox;
    selection_style_combo_->addItem("Lines"  , QVariant((int)GridRenderOptions::SelectionStyle::Lines  ));
    selection_style_combo_->addItem("Squares", QVariant((int)GridRenderOptions::SelectionStyle::Squares));
    selection_style_combo_->addItem("Dots"   , QVariant((int)GridRenderOptions::SelectionStyle::Dots   ));
    selection_style_combo_->setToolTip("Display of the cells with selected records: large marks for fully selected, "
                                       "small ones (one diagonal for lines) for partially selected cells");

    UI_TEST_OBJ_NAME(selection_style_combo_, "selection_style");

    connect(selection_style_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &GridViewConfigWidget::selectionStyleChanged);

    auto selection_style_label = new QLabel("Selection Style:");

    layout->addRow(selection_style_label, selection_style_combo_);

    //@TODO: hidden for now, the view uses its default style
    selection_style_label->setVisible(false);
    selection_style_combo_->setVisible(false);

    range_info_label_ = new QLabel;
    range_info_label_->setStyleSheet("QLabel { color : red; }");

    layout->addRow("", range_info_label_);

    export_button_ = new QPushButton("Export");

    UI_TEST_OBJ_NAME(export_button_, "export");

    layout->addRow("", export_button_);

    attachExportMenu();
    updateConfig();
    updateExport();
    updateDistributedVariable();
    updateUIFromSource();

    // Color mode label + layer panel at the bottom of the config pane.
    // DBContent leaves have no color (grid layers aren't color-coded) but the
    // icon column is still reserved so the sibling Annotations root can show
    // the compass icon. The label tracks the current color mode so the
    // default expansion depth (which follows the color mode) is discoverable.
    {
        config_layout->addWidget(new ColorModeLabel(view_->viewManager().appState(), this));

        layer_panel_ = createLayerPanel({ ViewLayerPanelWidget::nullCountColumn() }, view_->canShowAnnotations());

        config_layout->addWidget(layer_panel_);
    }

    //showSwitch(0, true);
}

/**
*/
GridViewConfigWidget::~GridViewConfigWidget() = default;

/**
*/
void GridViewConfigWidget::attachExportMenu()
{
    traced_assert(export_button_);

    //attach export menu
    QMenu* menu = new QMenu(export_button_);

    // entries built on each show: a view accepting geo images may be opened or closed after this widget
    auto buildEntries = [ this, menu ] ()
    {
        menu->clear();

        if (!view_->deckManager().viewsOfType<GeoImageSink>().empty())
        {
            auto export_geoview_action = menu->addAction("Export to GeographicView");
            connect(export_geoview_action, &QAction::triggered, this, &GridViewConfigWidget::exportToGeographicView);
        }

        auto export_geotiff_action = menu->addAction("Export to GeoTIFF");
        connect(export_geotiff_action, &QAction::triggered, this, &GridViewConfigWidget::exportToGeoTiff);
    };

    connect(menu, &QMenu::aboutToShow, this, buildEntries);

    export_button_->setMenu(menu);
}

/**
*/
void GridViewConfigWidget::viewInfoJSON_impl(nlohmann::json& info) const
{
    //!call base!
    VariableViewConfigWidget::viewInfoJSON_impl(info);

    //@TODO?
}

/**
*/
void GridViewConfigWidget::variableChangedEvent(int idx)
{
    if (idx == 0 || idx == 1)
        updateExport();
    else if (idx == 2)
        updateDistributedVariable();
}

/**
*/
void GridViewConfigWidget::dataSourceChangedEvent()
{
    updateVariableDataType();
    updateExport();
    updateUIFromSource();
}

/**
*/
void GridViewConfigWidget::redrawDone()
{
    VariableViewConfigWidget::redrawDone();

    updateExport();
    checkRanges();
}

/**
*/
void GridViewConfigWidget::loadingDone()
{
    VariableViewConfigWidget::loadingDone();

    updateExport();
    checkRanges();
}

/**
 * Notice: the asynchronous recompute commits the grid after loadingDone()/redrawDone()
 * and only signals the display change.
*/
void GridViewConfigWidget::onDisplayChange_impl()
{
    updateExport();
    checkRanges();
}

/**
*/
void GridViewConfigWidget::updateExport()
{
    traced_assert(view_);

    auto const_view = dynamic_cast<const GridView*>(view_);
    traced_assert(const_view);

    //no valid grid no export
    if (!const_view->isInit() || !const_view->model().hasValidGrid())
    {
        export_button_->setEnabled(false);
        export_button_->setToolTip("No grid data available");

        return;
    }

    bool enable_export = false;
    std::string tooltip;

    if (view_->showsAnnotation())
    {
        //annotation shown => allow export on users discretion
        enable_export = false;
        tooltip = "Export disabled for annotations";
    }
    else
    {
        //variables shown => allow if longitude-latitude is selected
        auto var_sel_x = variableSelection(0);
        auto var_sel_y = variableSelection(1);

        traced_assert(var_sel_x && var_sel_y);

        auto& dbc_man = view_->viewManager().dbContentManager();

        const auto& metavar_lon = dbc_man.metaVariable(dbcontent_vars::meta_var_longitude_.name());
        const auto& metavar_lat = dbc_man.metaVariable(dbcontent_vars::meta_var_latitude_.name());

        bool has_lon = var_sel_x->hasMetaVariable() && &var_sel_x->selectedMetaVariable() == &metavar_lon;
        bool has_lat = var_sel_y->hasMetaVariable() && &var_sel_y->selectedMetaVariable() == &metavar_lat;

        enable_export = has_lon && has_lat;

        const std::string tt_deactiv = "<html><head/><body>"
                                    "<p>To reenable export, please select the following variables.</p>"
                                    "<ul>"
                                    "<li><b>X Variable</b>: Meta - Longitude</li>"
                                    "<li><b>Y Variable</b>: Meta - Latitude</li>"
                                    "</ul>"
                                    "<p></p>"
                                    "</body></html>";

        tooltip = enable_export ? "" : tt_deactiv;
    }

    export_button_->setEnabled(enable_export);
    export_button_->setToolTip(QString::fromStdString(tooltip));
}

/**
*/
void GridViewConfigWidget::valueTypeChanged()
{
    view_->setValueType((grid2d::ValueType)value_type_combo_->currentData().toInt(), true);

    updateVariableDataType();
}

/**
*/
void GridViewConfigWidget::gridResolutionChanged()
{
    view_->setGridResolution((unsigned int)grid_resolution_box_->value(), true);
}

/**
*/
void GridViewConfigWidget::colorScaleChanged()
{
    view_->setColorScale(color_selection_->selectedScale(), true);
}

/**
*/
void GridViewConfigWidget::colorStepsChanged()
{
    view_->setColorSteps((unsigned int)color_steps_box_->value(), true);
}

/**
*/
void GridViewConfigWidget::colorLogScaleChanged()
{
    view_->setColorLogScale(color_log_check_->isChecked(), true);
}

/**
*/
void GridViewConfigWidget::minValueChanged()
{
    auto v_str = color_value_min_box_->isValid() ? color_value_min_box_->valueAsString() : "";

    view_->setMinValue(v_str, true);
}

/**
*/
void GridViewConfigWidget::maxValueChanged()
{
    auto v_str = color_value_max_box_->isValid() ? color_value_max_box_->valueAsString() : "";

    view_->setMaxValue(v_str, true);
}

/**
*/
void GridViewConfigWidget::selectionStyleChanged()
{
    view_->setSelectionStyle((GridRenderOptions::SelectionStyle)selection_style_combo_->currentData().toInt());
}

/**
*/
void GridViewConfigWidget::configChanged_impl()
{
    updateConfig();
    updateExport();
}

/**
*/
void GridViewConfigWidget::updateConfig()
{
    const auto& settings = view_->settings();

    value_type_combo_->blockSignals(true);
    value_type_combo_->setCurrentIndex(value_type_combo_->findData(QVariant((int)settings.value_type)));
    value_type_combo_->blockSignals(false);

    grid_resolution_box_->blockSignals(true);
    grid_resolution_box_->setMaximum(settings.max_grid_resolution);
    grid_resolution_box_->setValue((int)settings.grid_resolution);
    grid_resolution_box_->blockSignals(false);

    color_selection_->blockSignals(true);
    color_selection_->setSelectedScale((colorscale::ColorScale)settings.render_color_scale);
    color_selection_->blockSignals(false);

    color_steps_box_->blockSignals(true);
    color_steps_box_->setValue((int)settings.render_color_num_steps);
    color_steps_box_->blockSignals(false);

    color_log_check_->blockSignals(true);
    color_log_check_->setChecked(settings.render_color_log_scale);
    color_log_check_->blockSignals(false);

    //@TODO: updateDistributedVariable()?
    updateVariableDataType();

    color_value_min_box_->blockSignals(true);
    color_value_min_box_->setValue(settings.render_color_value_min);
    color_value_min_box_->blockSignals(false);

    color_value_max_box_->blockSignals(true);
    color_value_max_box_->setValue(settings.render_color_value_max);
    color_value_max_box_->blockSignals(false);

    selection_style_combo_->blockSignals(true);
    selection_style_combo_->setCurrentIndex(selection_style_combo_->findData(QVariant((int)view_->selectionStyle())));
    selection_style_combo_->blockSignals(false);
}

/**
*/
void GridViewConfigWidget::updateDistributedVariable()
{
    updateVariableDataType();

    bool var_empty = view_->variable(2).isEmpty();

    if (var_empty)
    {
        loginf << "setting distributed variable to empty";

        value_type_combo_->blockSignals(true);
        value_type_combo_->setCurrentIndex(value_type_combo_->findData(QVariant((int)grid2d::ValueType::ValueTypeCountValid)));
        value_type_combo_->blockSignals(false);
    }

    value_type_combo_->setEnabled(!var_empty);
}

/**
*/
void GridViewConfigWidget::updateVariableDataType()
{
    //determine actual datatype depending on selected variable and grid value type
    auto dtype = view_->currentDataType();

    color_value_min_box_->blockSignals(true);
    color_value_min_box_->setPropertyDataType(dtype);
    color_value_min_box_->blockSignals(false);

    color_value_max_box_->blockSignals(true);
    color_value_max_box_->setPropertyDataType(dtype);
    color_value_max_box_->blockSignals(false);
}

/**
*/
void GridViewConfigWidget::updateUIFromSource()
{
    bool shows_anno = view_->showsAnnotation();

    grid_resolution_box_->setVisible(!shows_anno);
    grid_resolution_placeh_label_->setVisible(shows_anno);

    value_type_combo_->setVisible(!shows_anno);
    value_type_placeh_label_->setVisible(shows_anno);
}

/**
*/
void GridViewConfigWidget::checkRanges()
{
    traced_assert(view_);

    auto const_view = dynamic_cast<const GridView*>(view_);
    traced_assert(const_view);

    range_info_label_->setText("");

    if (!const_view->isInit() || !const_view->model().hasValidGrid())
        return;

    if (const_view->isInit() && 
        const_view->model().hasValidGrid() && 
        render_widget_->customRangeInvalid())
        range_info_label_->setText("Please enter a valid range");
}

namespace
{
    struct ExportGeoViewConfig
    {
        GeoImageSink* view = nullptr;
        std::string   item_name;
    };

    /**
    */
    boost::optional<ExportGeoViewConfig> getExportGeoViewConfig(QWidget* parent,
                                                                const std::string& default_name,
                                                                const ViewDeckManager& deck_manager)
    {
        // views accepting geo images (e.g. GeographicView)
        auto geo_views = deck_manager.viewsOfType<GeoImageSink>();

        QDialog dlg(parent);
        dlg.setWindowTitle("Export to GeographicView");

        auto layout = new QVBoxLayout;
        dlg.setLayout(layout);

        auto flayout = new QFormLayout;
        layout->addLayout(flayout);

        auto view_sel = new QComboBox;
        UI_TEST_OBJ_NAME(view_sel, "view");

        for (auto v : geo_views)
        {
            auto view = dynamic_cast<const View*>(v);
            traced_assert(view);

            view_sel->addItem(QString::fromStdString(view->getName()));
        }
        if (view_sel->count() > 0)
            view_sel->setCurrentIndex(0);

        flayout->addRow("View:", view_sel);

        auto txt_edit = new QLineEdit;
        UI_TEST_OBJ_NAME(txt_edit, "grid_name");
        txt_edit->setText(QString::fromStdString(default_name));

        flayout->addRow("Grid Name:", txt_edit);

        layout->addStretch(1);

        auto button_layout = new QHBoxLayout;
        layout->addLayout(button_layout);

        auto button_ok     = new QPushButton("Ok");
        auto button_cancel = new QPushButton("Cancel");

        QObject::connect(button_ok    , &QPushButton::pressed, &dlg, &QDialog::accept);
        QObject::connect(button_cancel, &QPushButton::pressed, &dlg, &QDialog::reject);

        button_layout->addStretch(1);
        button_layout->addWidget(button_ok);
        button_layout->addWidget(button_cancel);

        auto okCB = [ = ] ()
        {
            button_ok->setEnabled(!txt_edit->text().isEmpty() && view_sel->currentIndex() >= 0);
        };
        QObject::connect(txt_edit, &QLineEdit::textEdited, okCB);
        QObject::connect(view_sel, QOverload<int>::of(&QComboBox::currentIndexChanged), okCB);

        okCB();
        
        if (dlg.exec() == QDialog::Rejected)
            return {};

        ExportGeoViewConfig config;
        config.item_name = txt_edit->text().toStdString();
        config.view      = geo_views.at(view_sel->currentIndex());

        return config;
    }
}

/**
*/
std::string GridViewConfigWidget::exportName() const
{
    auto var_sel = variableSelection(2);
    auto var = var_sel->selectionAsString();

    std::string name;
    name += (!var.first.empty() && !var.second.empty()) ? (var.first + " - " + var.second) : "";
    name += (!name.empty() ? " - " : "") + value_type_combo_->currentText().toStdString();

    return name;
}

/**
*/
void GridViewConfigWidget::exportToGeographicView()
{
    //grid with its render settings: the Geographic View renders it and can change its coloring
    auto grid = render_widget_->currentGrid();
    if (!grid.has_value())
    {
        QMessageBox::critical(this, "Error", "No grid available to send");
        return;
    }

    std::string name = exportName();

    auto export_config = getExportGeoViewConfig(this, name, view_->deckManager());
    if (!export_config.has_value())
        return;

    traced_assert(export_config->view);
    traced_assert(!export_config->item_name.empty());

    ViewPointGenAnnotation anno(export_config->item_name);

    Grid2DLayer layer = grid->first;
    layer.name = export_config->item_name;

    anno.addFeature(new ViewPointGenFeatureGrid(layer, grid->second));

    nlohmann::json j;
    anno.toJSON(j);

    export_config->view->addInternalAnnotation(j);
}

/**
*/
void GridViewConfigWidget::exportToGeoTiff()
{
    auto geo_image = render_widget_->currentGeoImage();
    if (!geo_image.has_value())
    {
        QMessageBox::critical(this, "Error", "No grid available to send");
        return;
    }

    std::string fn_default = view_->viewManager().appState().lastUsedPath() + "/" + exportName() + ".tif";

    auto fn = QFileDialog::getSaveFileName(this, "Export to GeoTIFF", QString::fromStdString(fn_default), "*.tif");
    if (fn.isEmpty())
        return;

    if (!GeoTIFF::writeGeoTIFF(fn.toStdString(), geo_image->first, geo_image->second))
        QMessageBox::critical(this, "Error", "Export to GeoTIFF failed.");
}
