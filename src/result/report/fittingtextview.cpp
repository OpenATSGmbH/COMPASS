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

#include "report/fittingtextview.h"

#include <QResizeEvent>
#include <QTextDocument>

namespace ResultReport
{

/**
 */
FittingTextView::FittingTextView(QWidget* parent)
:   QTextEdit(parent)
{
    setReadOnly(true);
    setFrameShape(QFrame::NoFrame);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    document()->setDocumentMargin(0);
    viewport()->setAutoFillBackground(false);
    setStyleSheet("QTextEdit { background: transparent; }");
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
}

/**
 */
QSize FittingTextView::sizeHint() const
{
    const int w = viewport()->width() > 0
                      ? viewport()->width()
                      : QTextEdit::sizeHint().width();
    document()->setTextWidth(w);
    return { w, static_cast<int>(document()->size().height()) + 2 };
}

/**
 * Notice: the minimum width must not track the current viewport width: that would ratchet the minimum to the
 * widest layout ever shown and keep the report pane from shrinking again. Height still follows the document height.
 */
QSize FittingTextView::minimumSizeHint() const
{
    return { 0, sizeHint().height() };
}

/**
 */
void FittingTextView::resizeEvent(QResizeEvent* e)
{
    QTextEdit::resizeEvent(e);
    document()->setTextWidth(viewport()->width());
    updateGeometry();
}

}
