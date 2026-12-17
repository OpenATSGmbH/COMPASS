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

#include "viewannotations.h"
#include "viewpointgenerator.h"

#include <map>

namespace view_annotations
{

/**
 */
std::vector<AnnotationGroup> scanForAnnotations(const nlohmann::json& view_point,
                                                const std::set<std::string>& feature_types)
{
    //scan view point for annotation features
    auto features = ViewPointGenVP::scanForFeatures(view_point, feature_types);

    std::map<std::string, AnnotationGroup> groups;

    for (const auto& feat : features)
    {
        PlotMetadata metadata;

        if (feat.feature_json.contains(ViewPointGenFeature::FeatureFieldNamePlotMetadata))
            metadata.fromJSON(feat.feature_json[ ViewPointGenFeature::FeatureFieldNamePlotMetadata ]);

        auto& group = groups[ metadata.plot_group_ ];
        group.name = metadata.plot_group_;

        Annotation anno;
        anno.feature_json = feat.feature_json;
        anno.metadata     = metadata;

        group.annotations.push_back(anno);
    }

    std::vector<AnnotationGroup> annotations;

    for (const auto& g : groups)
        annotations.push_back(g.second);

    return annotations;
}

} // namespace view_annotations
