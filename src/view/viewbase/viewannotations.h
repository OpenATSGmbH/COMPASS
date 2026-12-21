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

#include "plotmetadata.h"

#include "json.hpp"

#include <set>
#include <string>
#include <vector>

/**
 * The annotations of a view point as the variable views and the report figures show them (no UI).
 */
namespace view_annotations
{

struct Annotation
{
    PlotMetadata   metadata;
    nlohmann::json feature_json;
};

struct AnnotationGroup
{
    std::string             name;        // plot group name
    std::vector<Annotation> annotations; // in the order found
};

/// The annotations of a view point with the given feature types, in the order the views show them:
/// groups sorted by the plot group name, inside a group in the order found.
/// The report figures use the same order (report_figure::selectRenderEntries()).
std::vector<AnnotationGroup> scanForAnnotations(const nlohmann::json& view_point,
                                                const std::set<std::string>& feature_types);

} // namespace view_annotations
