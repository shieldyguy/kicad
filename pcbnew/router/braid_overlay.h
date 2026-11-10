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


#ifndef __BRAID_OVERLAY_H
#define __BRAID_OVERLAY_H

#include <optional>
#include <vector>

#include <eda_item.h>
#include <math/vector2d.h>
#include <wx/string.h>

namespace PNS {
class BRAID_BUNDLE;
class BRAID_PLACER;
}

/**
 * What the braid tool draws over a bundle being edited, besides the spine squares and stage
 * pills (EDIT_POINTS): a via ring on each dive via that may be dragged elsewhere, what the
 * cursor would grab lit before the press (a stage's whole stretch, the spot a new spine point
 * would go), and in a regroup drag the via floating under the cursor and the drop target it is
 * over lit.  The collision marks are in a colour no copper has (a magenta band over each
 * stretch blocked on both layers, a ring around what it hits and around each colliding body
 * piece).  One line of text, the layer pair by the bundle's start ("F.Cu + In2.Cu, blind vias
 * F.Cu-In2.Cu"); what things cost is said in the message panel.  Sizes are in screen pixels
 * where they must read at any zoom.
 */
class BRAID_OVERLAY : public EDA_ITEM
{
public:
    struct HANDLE
    {
        VECTOR2I m_pos;
        bool     m_hover = false;
    };

    /// The via in hand during a regroup drag, under the cursor.
    struct FLOATING
    {
        VECTOR2I m_pos;
        bool     m_onTarget = false;   ///< Over an open drop target.
    };

    struct BAND
    {
        std::vector<VECTOR2I> m_spine;   ///< Along the stretch.
        int                   m_width = 0;
    };

    struct RING
    {
        VECTOR2I m_pos;
        int      m_radius = 0;
    };

    /// A net the fan left out at one end: from its lane's end to its pad, as ratsnest would be.
    struct GAP
    {
        VECTOR2I m_lane;
        VECTOR2I m_pad;
    };

    BRAID_OVERLAY();

    EDA_ITEM* Clone() const override { return new BRAID_OVERLAY( *this ); }

    wxString GetClass() const override { return wxT( "BRAID_OVERLAY" ); }

    std::vector<int> ViewGetLayers() const override;

    const BOX2I ViewBBox() const override;

    void ViewDraw( int aLayer, KIGFX::VIEW* aView ) const override;

    /**
     * Rebuild the marks from the placer's bundle: blocked stretches, counted collisions (body
     * and fans), and the nets the fans left out (a dashed line from lane to pad, a ring on it).
     */
    void SetMarks( const PNS::BRAID_PLACER& aPlacer );

    int MarkCount() const { return (int) ( m_bands.size() + m_rings.size() + m_gaps.size() ); }

    /// A band over stage aStage's window of aBundle, across the whole bundle.
    static BAND StageBand( const PNS::BRAID_BUNDLE& aBundle, int aStage );

    /**
     * In a regroup drag, light the drop target the cursor is over when it is open: the stage
     * joined (or the net's own), the stage of its own it would get, or its lane on the front
     * layer.  Nothing when the target is not open or there is none.
     */
    void SetRegroupTarget( const PNS::BRAID_PLACER& aPlacer );

    std::vector<HANDLE>     m_handles;
    std::vector<HANDLE>     m_peels;        ///< Peel handles: where nets leave by a side.
    std::optional<VECTOR2I> m_peelFloating; ///< A peel handle in hand, under the cursor.
    std::optional<FLOATING> m_floating;
    std::optional<VECTOR2I> m_addPoint;   ///< Where pressing on the bundle adds a spine point.
    std::vector<BAND>       m_lit;        ///< Lit: what would be grabbed, or the drop target.
    std::vector<BAND>       m_bands;
    std::vector<RING>       m_rings;
    std::vector<GAP>        m_gaps;
    int                     m_viaRadius = 0;
    wxString                m_label;      ///< The layer pair, in words.
    VECTOR2I                m_labelPos;   ///< Where it goes: the bundle's start.
    wxString                m_changeLabel; ///< The layer change: the layer it goes on to.
    VECTOR2I                m_changePos;   ///< Beside the bundle at the change.
};

#endif // __BRAID_OVERLAY_H
