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
#include "projection/transformation.h"

#include <cpl_conv.h>

#include <boost/optional.hpp>

#include <string>

/*
 * The projection code passes WGS84 coordinates to GDAL as (longitude, latitude). Since GDAL 3, a WGS84
 * reference expects (latitude, longitude) unless the code sets the axis order. osgEarth (Geographic View
 * plugin) sets the GDAL option OGR_CT_FORCE_TRADITIONAL_GIS_ORDER for the whole process, which hides a
 * missing axis order setting. These tests switch that option off and select GDAL's default axis order.
 */

namespace
{

const double RefLat     = 47.0;
const double RefLon     = 16.0;
const double NorthM     = 5.0;
const double MPerDegLat = 111170.0; // approximate, at 47 deg latitude

/**
 * Sets GDAL's default axis order for the lifetime of the object, restores the previous options after.
 */
class GDALDefaultAxisOrder
{
public:
    GDALDefaultAxisOrder()
    {
        save("OGR_CT_FORCE_TRADITIONAL_GIS_ORDER", force_traditional_);
        save("OSR_DEFAULT_AXIS_MAPPING_STRATEGY", default_strategy_);

        CPLSetConfigOption("OGR_CT_FORCE_TRADITIONAL_GIS_ORDER", "NO");
        CPLSetConfigOption("OSR_DEFAULT_AXIS_MAPPING_STRATEGY", "AUTHORITY_COMPLIANT");
    }

    ~GDALDefaultAxisOrder()
    {
        restore("OGR_CT_FORCE_TRADITIONAL_GIS_ORDER", force_traditional_);
        restore("OSR_DEFAULT_AXIS_MAPPING_STRATEGY", default_strategy_);
    }

private:
    static void save(const char* key, boost::optional<std::string>& value)
    {
        const char* v = CPLGetConfigOption(key, nullptr);

        if (v)
            value = std::string(v);
    }

    static void restore(const char* key, const boost::optional<std::string>& value)
    {
        CPLSetConfigOption(key, value ? value->c_str() : nullptr);
    }

    boost::optional<std::string> force_traditional_;
    boost::optional<std::string> default_strategy_;
};

}

TEST_CASE("Transformation uses (longitude, latitude) order with GDAL's default axis order", "[projection][axis_order]")
{
    GDALDefaultAxisOrder axis_order;

    Transformation trafo;

    auto [ok, dx, dy] = trafo.distanceCart(RefLat, RefLon, RefLat + NorthM / MPerDegLat, RefLon);

    REQUIRE(ok);
    REQUIRE(dx == Approx(0.0).margin(0.001));
    REQUIRE(dy == Approx(NorthM).margin(0.05));

    auto [ok_off, lat, lon] = trafo.wgsAddCartOffset(RefLat, RefLon, 0.0, NorthM);

    REQUIRE(ok_off);
    REQUIRE(lat == Approx(RefLat + NorthM / MPerDegLat).margin(1e-6));
    REQUIRE(lon == Approx(RefLon).margin(1e-9));
}

TEST_CASE("FixedTransformation uses (longitude, latitude) order with GDAL's default axis order", "[projection][axis_order]")
{
    GDALDefaultAxisOrder axis_order;

    FixedTransformation trafo(RefLat, RefLon);

    auto [ok, dx, dy] = trafo.distanceCart(RefLat + NorthM / MPerDegLat, RefLon);

    REQUIRE(ok);
    REQUIRE(dx == Approx(0.0).margin(0.001));
    REQUIRE(dy == Approx(NorthM).margin(0.05));

    auto [ok_off, lat, lon] = trafo.wgsAddCartOffset(0.0, NorthM);

    REQUIRE(ok_off);
    REQUIRE(lat == Approx(RefLat + NorthM / MPerDegLat).margin(1e-6));
    REQUIRE(lon == Approx(RefLon).margin(1e-9));
}
