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

#include "catch.hpp"

#include "grid2d.h"
#include "grid2dlayer.h"

#include <cmath>
#include <limits>

namespace
{
    /// 4 x 2 cells of size 1, x 0 .. 4, y 10 .. 12
    void createGrid(Grid2D& grid)
    {
        std::string err;
        REQUIRE(grid.create(QRectF(0.0, 10.0, 4.0, 2.0),
                            grid2d::GridResolution().setCellCount(4, 2).setBorder(0.0),
                            "",
                            true,
                            &err));

        REQUIRE(grid.numCellsX() == 4);
        REQUIRE(grid.numCellsY() == 2);
    }

    size_t numSelected(const Grid2D& grid)
    {
        const auto& flags = grid.getFlags();

        size_t n = 0;
        for (int y = 0; y < flags.rows(); ++y)
            for (int x = 0; x < flags.cols(); ++x)
                if (flags(y, x) & grid2d::CellFlags::CellSelected)
                    ++n;

        return n;
    }

    bool isSelected(const Grid2D& grid, int x, int y)
    {
        return grid.getFlags()(y, x) & grid2d::CellFlags::CellSelected;
    }
}

TEST_CASE("Grid2D selection of positions", "[grid2d]")
{
    Grid2D grid;
    createGrid(grid);

    SECTION("a position selects its cell, rows from the minimum y")
    {
        CHECK(grid.select(1.5, 11.5, true));

        CHECK(numSelected(grid) == 1);
        CHECK(isSelected(grid, 1, 1));

        CHECK(grid.select(1.5, 11.5, false));
        CHECK(numSelected(grid) == 0);
    }

    SECTION("a position on a cell edge belongs to the next cell, the far grid edge to the last cell")
    {
        CHECK(grid.select(1.0, 10.0, true));
        CHECK(isSelected(grid, 1, 0));

        CHECK(grid.select(4.0, 12.0, true));
        CHECK(isSelected(grid, 3, 1));

        CHECK(numSelected(grid) == 2);
    }

    SECTION("positions outside the grid or invalid select nothing")
    {
        CHECK(!grid.select(-0.5, 10.5, true));
        CHECK(!grid.select(0.5, 12.5, true));
        CHECK(!grid.select(std::numeric_limits<double>::quiet_NaN(), 10.5, true));

        CHECK(numSelected(grid) == 0);
    }

    SECTION("partially: only a selected cell, unselecting clears it")
    {
        auto isPartial = [ & ] (int x, int y)
        {
            return (bool)(grid.getFlags()(y, x) & grid2d::CellFlags::CellSelectedPartially);
        };

        //no selected record in the cell => stays unselected
        CHECK(grid.select(0.5, 10.5, true, true));
        CHECK(!isSelected(grid, 0, 0));
        CHECK(!isPartial(0, 0));

        grid.select(0.5, 10.5, true);
        CHECK(grid.select(0.5, 10.5, true, true));
        CHECK(isSelected(grid, 0, 0));
        CHECK(isPartial(0, 0));

        //back to fully selected
        CHECK(grid.select(0.5, 10.5, false, true));
        CHECK(isSelected(grid, 0, 0));
        CHECK(!isPartial(0, 0));

        //unselecting a cell unselects it partially too
        grid.select(0.5, 10.5, true, true);
        CHECK(grid.select(0.5, 10.5, false));
        CHECK(!isSelected(grid, 0, 0));
        CHECK(!isPartial(0, 0));

        CHECK(!grid.select(-0.5, 10.5, true, true));
    }

    SECTION("a layer carries the flags, a reset clears them")
    {
        grid.select(2.5, 10.5, true);

        auto layer = grid.createLayer("count", grid2d::ValueTypeCountValid);
        REQUIRE(layer);
        REQUIRE(layer->hasFlags());
        CHECK(layer->flags(0, 2) & grid2d::CellFlags::CellSelected);

        grid.reset();
        CHECK(numSelected(grid) == 0);
    }
}

TEST_CASE("Grid2D counts the positions in a cell and the selected positions", "[grid2d]")
{
    Grid2D grid;
    createGrid(grid);

    const double nan = std::numeric_limits<double>::quiet_NaN();

    //in a cell, with and without a finite value
    grid.addValue(0.5, 10.5, 1.0);
    grid.addValue(0.5, 10.5, 2.0);
    grid.addValue(1.5, 11.5, nan);

    //outside the grid or without a position
    grid.addValue(-0.5, 10.5, 1.0);
    grid.addValue(nan, 10.5, 1.0);

    CHECK(grid.numAdded() == 2);
    CHECK(grid.numInGrid() == 3);

    //two selected records in one cell, unselecting and selecting partially are no selected positions
    CHECK(grid.select(0.5, 10.5, true));
    CHECK(grid.select(0.5, 10.5, true));
    CHECK(grid.select(1.5, 11.5, true, true));
    CHECK(grid.select(2.5, 11.5, false));
    CHECK(!grid.select(-0.5, 10.5, true));

    CHECK(grid.numSelectedPositions() == 2);
    CHECK(numSelected(grid) == 1);

    SECTION("a reset clears the counts")
    {
        grid.reset();

        CHECK(grid.numInGrid() == 0);
        CHECK(grid.numSelectedPositions() == 0);
    }

    SECTION("a new grid clears the counts")
    {
        createGrid(grid);

        CHECK(grid.numInGrid() == 0);
        CHECK(grid.numSelectedPositions() == 0);
    }
}

TEST_CASE("Grid2D cell bounds of a rectangle", "[grid2d]")
{
    Grid2D grid;
    createGrid(grid);

    SECTION("a rectangle inside a cell gives the cell")
    {
        const QRectF b = grid.cellBounds(QRectF(1.2, 10.2, 0.3, 0.3));

        CHECK(b.left() == Approx(1.0));
        CHECK(b.top()  == Approx(10.0));

        //the inner far edges belong to the next cells => just inside
        CHECK(b.right()  == Approx(2.0));
        CHECK(b.bottom() == Approx(11.0));
        CHECK(b.right()  < 2.0);
        CHECK(b.bottom() < 11.0);
    }

    SECTION("a rectangle across cells gives all touched cells, the outer edges are the grid bounds")
    {
        const QRectF b = grid.cellBounds(QRectF(0.5, 10.5, 3.0, 1.0));

        CHECK(b.left()   == 0.0);
        CHECK(b.top()    == 10.0);
        CHECK(b.right()  == 4.0);
        CHECK(b.bottom() == 12.0);
    }

    SECTION("a reversed rectangle")
    {
        const QRectF b = grid.cellBounds(QRectF(QPointF(2.5, 11.5), QPointF(1.5, 10.5)));

        CHECK(b.left()  == Approx(1.0));
        CHECK(b.right() == Approx(3.0));
        CHECK(b.right() < 3.0);
    }

    SECTION("a click without extent gives its cell")
    {
        const QRectF b = grid.cellBounds(QRectF(3.5, 11.5, 0.0, 0.0));

        CHECK(b.left()   == Approx(3.0));
        CHECK(b.top()    == Approx(11.0));
        CHECK(b.right()  == 4.0);
        CHECK(b.bottom() == 12.0);
    }

    SECTION("a rectangle over the whole grid is clamped to the grid bounds")
    {
        CHECK(grid.cellBounds(QRectF(-5.0, 5.0, 20.0, 20.0)) == grid.gridBounds());
    }

    SECTION("a rectangle outside the grid gives nothing")
    {
        CHECK(grid.cellBounds(QRectF(5.0, 10.0, 1.0, 1.0)).isNull());
        CHECK(grid.cellBounds(QRectF(0.0, 12.5, 1.0, 1.0)).isNull());
    }

    SECTION("an invalid grid gives nothing")
    {
        Grid2D empty;
        CHECK(empty.cellBounds(QRectF(0.0, 0.0, 1.0, 1.0)).isNull());
    }
}
