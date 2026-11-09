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

#include <vector>

#include <eda_item.h>
#include <math/vector2d.h>
#include <wx/string.h>

namespace PNS {
class BRAID_PLACER;
}

/**
 * What the braid tool draws over a bundle being edited, besides the spine squares and stage
 * pills (EDIT_POINTS): the regroup handles (a via ring on each diving net's dive via, a small
 * diamond for a front layer net), the ghosts of a regroup drag with their costs, and the
 * collision marks in a colour no copper has (a magenta band over each stretch blocked on both
 * layers, a ring around what it hits and around each colliding body piece).  Sizes are in
 * screen pixels where they must read at any zoom.
 */
class BRAID_OVERLAY : public EDA_ITEM
{
public:
    struct HANDLE
    {
        VECTOR2I m_pos;
        bool     m_dives = false;
        bool     m_hover = false;
        bool     m_active = false;
    };

    struct GHOST
    {
        VECTOR2I m_pos;
        wxString m_label;
        bool     m_available = false;
        bool     m_chosen = false;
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

    BRAID_OVERLAY();

    EDA_ITEM* Clone() const override { return new BRAID_OVERLAY( *this ); }

    wxString GetClass() const override { return wxT( "BRAID_OVERLAY" ); }

    std::vector<int> ViewGetLayers() const override;

    const BOX2I ViewBBox() const override;

    void ViewDraw( int aLayer, KIGFX::VIEW* aView ) const override;

    /// Rebuild the marks from the placer's bundle: blocked stretches and counted collisions.
    void SetMarks( const PNS::BRAID_PLACER& aPlacer );

    int MarkCount() const { return (int) ( m_bands.size() + m_rings.size() ); }

    std::vector<HANDLE> m_handles;
    std::vector<GHOST>  m_ghosts;
    std::vector<BAND>   m_bands;
    std::vector<RING>   m_rings;
    int                 m_viaRadius = 0;
};

#endif // __BRAID_OVERLAY_H
