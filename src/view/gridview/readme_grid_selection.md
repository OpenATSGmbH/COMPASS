# Grid view selection

Selection in the Grid View: rectangle selection with modifier keys and a delete selection button as in the
Scatterplot View, display of the selected cells, update on selections made in other views.

## Status

S1 - S6 implemented (2026-11-30), unit tests pass. S7 (manual check in the application) open.

Extension (same day): partially and fully selected cells are distinguished. Flag
`grid2d::CellSelectedPartially` (with `CellSelected`: the cell holds unselected records too), set by
`Grid2D::select(x, y, ok, partially = true)` for the unselected records in a second pass of
`buildGridFromStash()` (after all selected cells are known, only if any record is selected). The border is
crossed diagonally once ("/") for a partially selected cell, twice (X) for a fully selected one;
`GridViewRenderWidget::selectedImageCells()` returns the cells with a `full` flag.

Border alignment (same day): the borders are no longer inset per cell. The cell edges are computed once on
whole pixels (rounded like the scaled grid image) and shared by neighboring cells, so two selected neighbors
have one 1 px line between them instead of two. The border lies on the first pixel column / row of a cell;
its right / bottom edge is the first column / row of the next cell.

Selection styles (same day): `GridRenderOptions::selection_style`, default `Dots`. Switched with the
"Selection Style" combo of the config widget (`GridView::setSelectionStyle()`); not a config parameter, each view
starts with `Dots`. The combo row is hidden for now (`@TODO` in `GridViewConfigWidget`), so the view always
uses `Dots`. A change only repaints the chart (same path as the grid opacity), no recompute. Chosen from a visual comparison of ten styles (lines, fills, hatching, region outline, dimming, dots,
squares, fraction bar):
- `Lines`: the border with the diagonals described above.
- `Squares`: a centered square, 70 % of the cell's width and height if fully selected, 40 % if partially
  selected; on whole pixels, at least one pixel, not antialiased. One `fillRect()` per cell (one path of all
  squares was up to 85 times slower: 323 ms vs. 3.7 ms for 177,000 squares in the benchmark below).
- `Dots`: a centered dot, radius 34 % of the shorter cell side if fully selected, 18 % if partially selected,
  at least 1.2 px. Stamped: per paint one image per dot size at the device resolution (`dotImage()`), copied to
  each cell center on whole device pixels. Antialiased from a radius of 3 px, crisp below. Filling all dots as
  one antialiased path took seconds per paint for many cells (benchmark, 1600 x 1000 px: 44,000 dots of radius
  2 px 8 s as a path, 2 ms stamped; 2,700 dots of radius 8 px 230 ms vs. 0.3 ms).
The cell color stays visible around squares and dots. The sizes are constants in `gridviewchart.cpp`.
(An earlier `Blobs` style, full cell filled / half filled below the diagonal, was replaced by `Squares`.)

Deviations from the steps below:
- S1: the position overload is `bool Grid2D::select(double x, double y, bool ok)`, named like the other
  `select()` overloads.
- S4: the border color is the selected special color of the color map (`ColorMap::SpecialColorSelected`,
  yellow, as the legend and the old fill use it), via `GridViewRenderWidget::selectionColor()`, so the render
  widget stays independent of the model. Whether a selection exists is computed by the render widget per
  rendering (`gridHasSelection()`), not stored in `GridDisplayData`. The selected cells of a region come from
  `GridViewRenderWidget::selectedImageCells()`, which does the north-up flip.
- S2 / S5: no model unit tests, as the existing model tests use only the static annotation path (a model
  with buffers needs the DB content manager). Covered by the `Grid2D` tests (`test_grid_selection.cpp`) and
  S7.

## Scope

- **Rectangle selection** with the Select tool. Without a modifier the new selection replaces the old one,
  with Ctrl the selected records are added (same rule as Scatterplot and Histogram View, the only modifier
  used there).
- **Delete Selection** button, clears the selection of all loaded records.
- **Display:** a yellow border (`ColorMap::SpecialColorSelected`) around every cell that contains at least one
  selected record, crossed once diagonally if partially selected, twice if fully selected (see Status).
- **Cross selection:** a selection made in another view updates the borders.

Not in scope (see Follow-ups): a display that adapts to the zoom level.

Added later: an **Invert Selection** button (`GV_INVERT_SELECTION_TOOL`, `ViewModel::invertSelection()`), as in the
Scatterplot View, before Delete Selection.

## Existing pieces

- **Selection state** is the `selected` column of the buffers, shared by all views. `ViewModel::clearSelection()`
  resets it, `VariableViewStashModel::selectData()` sets it for the records inside an x/y rectangle (skipping
  groups hidden in the layer panel) and emits `selectionChangedSignal()`. `GridView` already forwards
  that signal to the view manager (`gridview.cpp`, `emitSelectionChange`).
- **Cross selection path** already works up to the grid: `ViewManager::selectionChangedSignal()` →
  `View::selectionChangedSlot()` → `GridView::updateSelection_impl()` → `redrawData(true)` → recompute.
  The recompute refills the stash including `selected_values` and calls `GridViewModel::buildGridFromStash()`.
- **Cell flags:** `Grid2D` has a flag matrix (`flags_`, `grid2d::CellFlags::CellSelected`, `select(x, y)`,
  `select(roi)`), reset in `Grid2D::reset()`, copied into `Grid2DLayer::flags` by `createLayer()`. Not filled
  by the Grid View yet. Flags are not written to JSON.
- **Fill rendering:** `Grid2DLayerRenderer::render()` fills flagged cells with the selection color if
  `Grid2DRenderSettings::show_selected` is set (default `true`). That fill is what we don't want (it hides the
  cell color).
- **Rectangle tool plumbing:** the tool id `GV_SELECT_TOOL` exists, and `GridViewChart` already handles
  `rectangleRequested()` (rubber band, `sendSelectedRegion()` → `rectangleSelected()`), as used by the zoom
  rectangle tool. `GridViewWidget::registerTools()` leaves two empty spacers where the selection tools go.
- **Painting:** `GridViewChart::paintGrid()` crops the grid image to the visible area and scales it to the plot
  rectangle on every paint, in screen pixels. Overlays and labels are painted after it.

## Decisions

- **Selection is position based**, as in the Scatterplot View: a record belongs to the cell of its x/y
  position, whether or not it has a value of the distributed variable. A cell can therefore get a border
  without a value (selected records without a value lie there).
- **The rectangle snaps to cells:** all cells touched by the rectangle are selected completely, so the border
  afterwards matches exactly the cells the user dragged over. Implemented by expanding the rectangle to the
  cell bounds and calling the existing `selectData()`, which keeps its hidden group handling.
- **Borders are painted by the chart, not rendered into the grid image.** The grid image is rendered with
  `show_selected = false`. Consequences: the image, the Geographic View export and the geo image carry no
  selection; report figures and screenshots of the chart show it (as the selected points of the Scatterplot
  View).
- **Border style:** cosmetic pen of 1 px in the selected color of the color map, on cell edges snapped to whole
  pixels shared by neighboring cells, so neighboring selected cells don't merge into double lines (see Status).

## Steps

### S1 - Grid2D helpers

- `bool Grid2D::select(double x, double y, bool ok)`: sets / clears `CellSelected` on the cell of the position
  (via `index()`), returns false for invalid or out-of-range positions.
- `QRectF Grid2D::cellBounds(const QRectF& roi) const`: bounds of the cells touched by `roi` (via
  `indices()`), empty if `roi` misses the grid. Notice: the far edges of the snapped rectangle are the near
  edges of the next cells, and `selectData()` compares inclusively; records exactly on such an edge would be
  selected too. Shrink the far edges by a tiny fraction of the cell size.
- Unit tests in `src/view/unit_tests/test_grid_model.cpp` (or a new `test_grid_selection.cpp`): flag of a
  position, out of range, `cellBounds()` of rectangles inside, across and outside the grid.

### S2 - Flags from the selection in the model

- `GridViewModel::buildGridFromStash()`: in the loop that adds the values, call `grid_->select(x, y, true)` for
  rows with `gds.selected_values[ i ]` and a valid position. Hidden groups are skipped already.
- Covers the cross selection and layer toggles (`layerVisibilityChanged()` builds the grid again), since both
  run through `buildGridFromStash()`.
- Test in `test_grid_model.cpp`: buffers with selected rows → flags set on exactly their cells, hidden group
  → no flags.

### S3 - No fill in the grid image

- `GridViewRenderWidget::updateRendering()`: `render_settings.show_selected = false` before
  `Grid2DLayerRenderer::render()`. `render_settings_` (and so `currentGrid()`) keeps it.
- `currentGrid()` hands out the layer with empty `flags`, so a later re-render elsewhere with
  `show_selected = true` cannot fill cells.
- Check that annotation grids are unaffected (they carry no flags).

### S4 - Painting the borders

- New `GridViewChart::paintSelection(QPainter&, const QRect& grid_region, const QRectF& r_paint)`, called at the
  end of `paintGrid()` with the cropped image region and its paint rectangle. Reads `Grid2DLayer::flags` of the
  displayed layer (accessor on the render widget, as `gridRendering()`).
- For each flagged cell inside the cropped region: cell rectangle in plot pixels (`r_paint` divided by the
  region size), inset, collected into a `std::vector<QRectF>` and drawn with one `drawRects()` call. Painted
  under the overlays and labels, clipped to the plot area.
- **Orientation:** the flags are in grid index order like the values (row 0 = minimum y); the image rows are
  flipped for north-up grids. Use the same flip as the renderer does for the values. Notice: the existing
  fill branch in `Grid2DLayerRenderer::render()` reads the flags without that flip (latent, unused so far,
  left as is).
- Skip painting if the layer has no flags (`hasFlags()`) or no cell is flagged (cheap check in the model,
  e.g. a `has_selection` field in `GridDisplayData`).
- Test in `test_grid_render_widget.cpp`: render a small grid with one flagged cell to an image, border pixels
  in the selection color at the expected position (north-up and not), the cell interior keeps its color.

### S5 - Model selection entry

- `GridViewModel::selectRectangle(const QRectF& chart_rect, bool add_to_selection)`: does nothing without a grid
  (`grid_`) or with pending processing (the grid is being rebuilt); otherwise snaps the normalized rectangle
  with `cellBounds()` and calls `selectData(..., 0, 1, add_to_selection, false)` (no datetime axes in the Grid
  View).
- Test in `test_grid_model.cpp`: rectangle over part of a cell selects all records of that cell; with
  `add_to_selection` the previous selection stays.

### S6 - Tools

- `GridViewWidget::registerTools()`, as `ScatterPlotViewWidget::registerTools()`:
  - **Select** (`GV_SELECT_TOOL`, key S, `select_action.png`, cross cursor, mode tool): requests a rectangle,
    the callback reads `QApplication::keyboardModifiers() & Qt::ControlModifier` and calls
    `selectRectangle()`.
  - **Delete Selection** (new id `GV_DELETE_SELECTION_TOOL`, `select_delete.png`, trigger tool): calls
    `clearSelection()`.
  - Both enabled only if the render widget is drawn and the view shows variables (not an annotation).
  - Order: Select, Zoom Rectangle | Delete Selection | Zoom Home (fills the existing spacer pair).
- Update the comment of `registerTools()` (currently "The selection tools are not offered").

### S7 - Manual check

- Select in the Grid View, with and without Ctrl; Delete Selection; selection appears in the Scatterplot and
  Table View.
- Select in the Table and Scatterplot View → borders in the Grid View, including partially selected cells.
- Hide a layer in the layer panel → its records neither selectable nor bordered.
- Export to Geographic View and geo image: no selection in either.
- Zoom in on a dense grid with a large selection: cell colors visible inside the borders.

## Known limitation

At overview zoom with many cells (cells of a few pixels or less) a large selection turns into a yellow area,
because the 1 px border covers most of a small cell. Accepted for now, see Follow-ups.

## Follow-ups

- Level of detail: below a cell size of about 6 - 8 px, draw the outline of the selected region (and/or a
  screen space hatch) instead of per-cell borders.
- Dark casing under the yellow line for contrast on light color scales and map backgrounds.
- Flags-only update on selection changes instead of a full recompute (the grid values don't change).
