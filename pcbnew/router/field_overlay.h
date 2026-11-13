/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef FIELD_OVERLAY_H
#define FIELD_OVERLAY_H

#include <optional>
#include <vector>

#include <eda_item.h>
#include <layer_ids.h>
#include <math/box2.h>
#include <math/vector2d.h>
#include <wx/string.h>


/**
 * What Route Field draws over the whole board while it is active: some of the field's lanes
 * and hops (thin, faint, in their layers' colours), the drawn shapes and their handles (hubs
 * round, stroke points square; the selected shape's brighter),
 * the bands' lanes (a tight bundle in the lane layer's colour), saddles where two shapes meet,
 * the pen's rubber band, the planned copper (faint, its layers' colours), the dots (vias where
 * pads reach the field), problem pads ringed, and a part the plan moves (where it was faint,
 * where it goes bright with its pads there, an arrow between).  One line of text by the first shape says
 * what the planner is doing.  Sizes that must read at any zoom are in screen pixels.
 */
class FIELD_OVERLAY : public EDA_ITEM
{
public:
    struct HANDLE
    {
        VECTOR2I m_pos;
        bool     m_hover = false;
        bool     m_selected = false;   ///< Its shape is the selected one.
        bool     m_hub = false;        ///< A hub (round), else a stroke's point (square).
    };

    struct TRACK
    {
        PCB_LAYER_ID          m_layer = F_Cu;
        double                m_width = 0;
        std::vector<VECTOR2D> m_pts;
    };

    struct RING
    {
        VECTOR2I m_pos;
        int      m_radius = 0;
    };

    /// A part the plan moves: its courtyard where it is and where it goes, its pads there.
    struct MOVED
    {
        BOX2I                              m_from;
        BOX2I                              m_to;
        std::vector<std::vector<VECTOR2I>> m_pads;
    };

    FIELD_OVERLAY();

    EDA_ITEM* Clone() const override { return new FIELD_OVERLAY( *this ); }

    wxString GetClass() const override { return wxT( "FIELD_OVERLAY" ); }

    std::vector<int> ViewGetLayers() const override;

    const BOX2I ViewBBox() const override;

    void ViewDraw( int aLayer, KIGFX::VIEW* aView ) const override;

    PCB_LAYER_ID                       m_laneLayer = In2_Cu;
    PCB_LAYER_ID                       m_hopLayer = B_Cu;
    std::vector<std::vector<VECTOR2D>> m_lanes;
    std::vector<std::vector<VECTOR2D>> m_hops;
    std::vector<std::vector<VECTOR2D>> m_curves;      ///< The strokes' curves.
    int                                m_selectedCurve = -1;
    std::vector<std::vector<VECTOR2I>> m_polylines;   ///< The strokes' clicked points.
    std::vector<std::vector<VECTOR2D>> m_bandLanes;   ///< The bands' nets' lanes.
    double                             m_bandWidth = 0;
    std::vector<VECTOR2I>              m_saddles;
    std::optional<VECTOR2I>            m_rubberFrom;  ///< The pen's last point ...
    std::optional<VECTOR2I>            m_rubber;      ///< ... and its next.
    std::vector<HANDLE>                m_handles;
    std::vector<TRACK>                 m_copper;
    PCB_LAYER_ID                       m_powerLayer = In2_Cu;
    std::vector<std::vector<VECTOR2D>> m_regions;     ///< The power layer's regions' outlines and holes.
    std::vector<VECTOR2I>              m_dots;
    int                                m_viaRadius = 0;
    std::vector<RING>                  m_rings;
    std::vector<MOVED>                 m_moved;
    wxString                           m_label;
    VECTOR2I                           m_labelPos;
    bool                               m_stale = false;   ///< The copper is from before the
                                                          ///< last change (planning).
};

#endif // FIELD_OVERLAY_H
