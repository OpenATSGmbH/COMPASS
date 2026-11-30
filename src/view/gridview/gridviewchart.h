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

#include "chartview.h"

#include <QPointer>

class GridViewRenderWidget;

namespace QtCharts
{

/**
 * Chart view of the grid render widget. Paints the background, the grid image and the sectors above
 * the chart, and handles the mouse for the tools of the render widget.
 */
class COMPASS_VIEW_API GridViewChart : public ChartView
{
    Q_OBJECT
public:
    GridViewChart (GridViewRenderWidget* render_widget,
                   QChart* chart,
                   QWidget* parent = nullptr);
    virtual ~GridViewChart();

    virtual void onToolChanged() override;

    void resetZoom();
    void zoom(const QPointF& p1, const QPointF& p2);

    /// current axis ranges (x = first axis, y = second axis), empty without axes
    QRectF viewLonLat() const;
    /// with an active background: aspect ratio of the plot and zoom / pan limits applied to the axis ranges
    void applyViewLimits();
    /// sets the axis ranges (x = first axis, y = second axis), limits applied
    void setView(const QRectF& r);

protected:
    void sendSelectedRegion();

    virtual void wheelEvent(QWheelEvent* event) override;

    virtual bool handleMousePress(Qt::MouseButtons buttons, const QPointF& widget_pos) override;
    virtual bool handleMouseRelease(Qt::MouseButtons buttons, const QPointF& widget_pos, bool update_pos) override;
    virtual bool handleMouseMove(Qt::MouseButtons buttons, const QPointF& widget_pos) override;

    virtual void paintCustomItems(QPaintEvent* e, QPainter& painter) override;

    void paintGrid(QPainter& painter, const QRectF& plot_area);
    void paintSelection(QPainter& painter, const QRectF& plot_area);
    bool visibleGridRegion(const QRectF& plot_area, QRect& region, QRectF& r_paint) const;
    void setAxisRanges(const QRectF& r);
    /// the user changed zoom or position => kept by the render widget (e.g. across a load)
    void userViewChanged();

    // a released chart view is deleted later, it can outlive its render widget
    QPointer<GridViewRenderWidget> render_widget_;

    bool applying_limits_ = false;
    bool limits_pending_  = false; // applyViewLimits() scheduled after a plot area change

    QPoint  p1_;
    QPointF p1_data_;

    QPoint  p2_;
    QPointF p2_data_;

    bool    drag_data_init_ {false};
    QPointF drag_data_;
};

}
