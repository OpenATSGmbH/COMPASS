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

#include "compass_view_export.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <QWidget>
#include <QPointer>

#include "appmode.h"
#include "configpanelstate.h"
#include "ui_test_testable.h"
#include "traced_assert.h"

#include <boost/optional.hpp>

#include <limits>

//class EventProcessor;
class View;
class ViewModel;
class ViewRenderWidget;
class ViewToolWidget;
class ViewConfigWidget;
class ViewToolSwitcher;
class ViewLoadStateWidget;
class ViewPresetWidget;
class ViewInfoWidget;
class ViewLayerTreeModel;
class DBContentDataSet;

class QSplitter;
class QLayout;
class QHBoxLayout;

/**
@brief Base class for a views "display" component.

A view widget bases on a QWidget and provides a way to display
the views data, which is held in a model.

A ViewWidget consists of a standard layout with a set of typical components located at predefined regions of the widget.
Some of them need to be derived and set manually in the derived ViewWidget's constructor, some are pregenerated and can
be used directly.
_____________________________________________________________________________
|_ViewPresetWidget____|________ViewToolWidget________________________________|
|                                              ||                            |
| ViewRenderWidget                             || ViewConfigWidget           |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                DATA AREA                     <>       CONFIG AREA          |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                                              ||                            |
|                                              ||____________________________|
|                                              ||ViewInfoWidget              |
|                                              ||                            |
|                                              ||____________________________|
|                                              ||ViewLoadStateWidget         |
|______________________________________________||____________________________|
|'Lower widget'                                                              |
|____________________________________________________________________________|

ViewModel and ViewRenderWidget [derive]: The model holds and processes the data of the view, the render widget
visualizes it (e.g. a graph). The render widget is located on the left side of the widget.
Both are set via setRenderWidget() in the constructor of the derived class. The view owns the model.
The view widget runs the data flows of the view (load, update, clear, redraw) on the model and the render widget.

ViewConfigWidget [derive]: Implements a configuration area for the view located on the right side of the widget.
Needs to be derived and then set via setConfigWidget() in the constructor of the derived class.

ViewPresetWidget: Widget for selecting and editing view presets. No need to derive.

ViewToolWidget: A toolbar located above the render widget, holding the view's needed tool buttons and actions.
The toolbar is created in setRenderWidget(), from the tool switcher of the render widget. It shows the tools
registered there (ViewRenderWidget::registerTool()).

ViewLoadStateWidget: A widget located below the configuration area. Provides state information for the view
and means to update the view manually. Interacts with the ViewWidget to e.g.issue reloads and redraws,
ot to obtain state information from it.

'Lower widget': This is a widget residing on the bottom along the whole ViewWidget's width.
Any QWidget derived class can be set as the 'lower widget' via setLowerWidget().
The widget's container is only visible if the widget is set.

The ViewWidget acts both to generate the basic layout and to handle interaction between all these components.
It also serves as the View's main interface to all ui and display functionality.
*/
class COMPASS_VIEW_API ViewWidget : public QWidget, public ui_test::UITestable
{
    Q_OBJECT

signals:
    void viewRefreshed();
    /// the display of the render widget changed (redraw, new display data)
    void displayChangedSignal();

public:
    /// gives the display data of the model and the render options of the view to the render widget
    typedef std::function<void()>                UpdateDisplayFunc;
    typedef std::function<void(nlohmann::json&)> DataInfoFunc;

    ViewWidget(View* view, QWidget* parent = nullptr);
    virtual ~ViewWidget();

    void updateToolWidget();
    void updateLoadState();
    void updateInfoWidget();
    void updateComponents();

    bool refreshView();
    void clearData();

    void loadingStarted();
    void loadingDone();
    void redrawStarted();
    void redrawDone();
    virtual void appModeSwitch(AppMode app_mode);
    void configChanged();

    // data flows, run on the model and the render widget

    void updateFromSource(const DBContentDataSet& source,
                          const std::vector<std::string>& names, bool reset, bool last);
    /// Redraws the display. recompute: the model computes the display data again, can run asynchronously.
    /// notify: emits the redraw start and end to the components (manual redraws, e.g. ViewLoadStateWidget).
    void redrawData(bool recompute, bool notify = false);
    void liveReload();
    /// a reload follows the next clear, see ViewModel::beginDataReload()
    void beginDataReload();
    /// the model's layers fill the panel's data rows, through a ViewLayerPanelAdapter (owned by the panel's model)
    void attachLayerPanel(ViewLayerTreeModel* layer_model);
    /// the model of the attached layer panel, nullptr if none or gone
    ViewLayerTreeModel* layerPanelModel() const;

    // data state

    bool hasData() const;
    virtual bool hasAnnotations() const;
    bool hasContent() const;
    bool hasVisibleContent() const;
    bool isDrawn() const;
    bool isContentDrawn() const;
    /// the model still processes data asynchronously, see ViewModel::hasPendingProcessing()
    bool hasPendingProcessing() const;

    // screenshots

    virtual bool hasScreenshotContent() const;
    /// the contents of the render widget as an image
    virtual QImage renderData();

    ViewModel& model() { traced_assert(model_); return *model_; }
    const ViewModel& model() const { traced_assert(model_); return *model_; }
    ViewRenderWidget& renderWidget() { traced_assert(render_widget_); return *render_widget_; }
    const ViewRenderWidget& renderWidget() const { traced_assert(render_widget_); return *render_widget_; }

    ViewConfigWidget* getViewConfigWidget() { traced_assert(config_widget_); return config_widget_; }
    const ViewConfigWidget* getViewConfigWidget() const { traced_assert(config_widget_); return config_widget_; }

    std::string loadedMessage() const;

    void init();
    bool isInit() const { return init_; }

    void runPostInit();

    bool isVariableSetLoaded() const;

    View* getView() { return view_; }

    nlohmann::json viewInfoJSON() const;

    boost::optional<QString> uiGet(const QString& what = QString()) const override final;
    nlohmann::json uiGetJSON(const QString& what = QString()) const override final;
    void uiRefresh() override final;

    QImage renderContents();

    void databaseOpened();
    void databaseClosed();

    static QIcon getIcon(const std::string& fn);

    static const int DataWidgetStretch;
    static const int ConfigWidgetStretch;

    static const int ToolScreenshot;
    static const int ToolConfigPanel;

protected:
    ViewToolWidget* getViewToolWidget() { traced_assert(tool_widget_); return tool_widget_; }
    const ViewToolWidget* getViewToolWidget() const { traced_assert(tool_widget_); return tool_widget_; }
    ViewToolSwitcher* getViewToolSwitcher() { traced_assert(tool_switcher_); return tool_switcher_; }
    const ViewToolSwitcher* getViewToolSwitcher() const { traced_assert(tool_switcher_); return tool_switcher_; }
    ViewLoadStateWidget* getViewLoadStateWidget() { traced_assert(state_widget_); return state_widget_; }
    const ViewLoadStateWidget* getViewLoadStateWidget() const { traced_assert(state_widget_); return state_widget_; }
    ViewPresetWidget* getViewPresetWidget() { return preset_widget_; }
    const ViewPresetWidget* getViewPresetWidget() const { return preset_widget_; }
    ViewInfoWidget* getViewInfoWidget() { return info_widget_; }
    const ViewInfoWidget* getViewInfoWidget() const { return info_widget_; }

    /**
     * Reimplement to provide the ViewLoadStateWidget with view specific load information.
     */
    virtual std::string loadedMessage_impl() const { return ""; }

    /**
     * Reimplement for specific initialization behavior.
     */
    virtual void init_impl() const {}

    /**
     * Reimplement to add additional information to the view's view info.
     */
    virtual void viewInfoJSON_impl(nlohmann::json& info) const {}

    /**
     * Reimplement to show the info widget or not.
     */
    virtual bool showInfoWidget() { return false; }

    /// Sets the model (NOT owned, the view owns it and it must outlive the view widget) and the render widget
    /// (shown in the data area). update_display gives the render widget the display data of the model and the
    /// render options of the view. It runs on each new display data of the model and on each redraw without
    /// recompute. initial_display: the render widget shows the display before the first load, it does not
    /// count as drawn.
    void setRenderWidget(ViewModel* model,
                         ViewRenderWidget* render_widget,
                         const UpdateDisplayFunc& update_display,
                         bool initial_display = true);
    /// replaces the default data view info (of the model, then of the render widget)
    void setDataInfoFunc(const DataInfoFunc& func) { data_info_ = func; }
    /// The render widget changed its display without a redraw of the view widget (e.g. an asynchronous commit).
    /// Notifies the components, not during a redraw of the view widget, which notifies them itself.
    void renderDisplayChanged();

    void setConfigWidget(ViewConfigWidget* w);
    void setLowerWidget(QWidget* w);

    void resizeEvent(QResizeEvent* event) override;

private:
    void createStandardLayout();
    void connectWidgets();
    void registerHostTools();

    void updateConfigPanel(config_panel::UserAction action);

    /// the model has new display data, e.g. from the commit of an asynchronous recompute
    void displayDataChanged();
    nlohmann::json dataInfoJSON() const;

    /// the model finished asynchronous processing - emits the deferred
    /// viewRefreshed() edge (see loadingDone)
    void modelProcessingFinished();

    /// viewRefreshed() was held back in loadingDone() because the model was still
    /// processing the load asynchronously
    bool refresh_pending_ = false;

    /// inside redrawData(), which notifies the components itself
    bool redrawing_ = false;

    static const int PresetSelectionWidth  = 200;
    static const int PresetSelectionSpacer = 20;
    static const int DataMinWidth          = 250;

    /// The view the widget is part of
    View* view_ = nullptr;

    //containers
    QHBoxLayout*    top_layout_              = nullptr;
    QSplitter*      main_splitter_           = nullptr;
    QWidget*        data_widget_container_   = nullptr;
    QWidget*        config_widget_container_ = nullptr;
    QWidget*        lower_widget_container_  = nullptr;
    QWidget*        right_widget_            = nullptr;

    //view widget components
    ViewToolWidget*      tool_widget_   = nullptr;
    ViewModel*           model_         = nullptr; // NOT owned
    QPointer<ViewLayerTreeModel> layer_panel_model_; // of the attached layer panel, owned by the config widget
    ViewRenderWidget*    render_widget_ = nullptr;
    ViewConfigWidget*    config_widget_ = nullptr;
    ViewInfoWidget*      info_widget_   = nullptr;
    ViewLoadStateWidget* state_widget_  = nullptr;
    ViewPresetWidget*    preset_widget_ = nullptr;
    
    QWidget*             lower_widget_  = nullptr;

    /// the switcher the toolbar shows, of the render widget
    ViewToolSwitcher* tool_switcher_ = nullptr;

    UpdateDisplayFunc update_display_;
    DataInfoFunc      data_info_;

    bool init_ = false;

    config_panel::State config_panel_state_ = config_panel::State::Expanded;
    /// no width yet counts as wide, so the first width can collapse the panel
    int config_panel_view_width_ = std::numeric_limits<int>::max();
};
