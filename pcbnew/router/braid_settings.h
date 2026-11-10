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

#ifndef BRAID_SETTINGS_H
#define BRAID_SETTINGS_H

#include <string>

#include <settings/nested_settings.h>

namespace PNS
{
class BRAID_PLACER;
}

/**
 * The braid router's settings, kept with the project: a section "board.braid" of the project
 * file (.kicad_pro), saved when the project is.  A new bundle starts from them (ApplyTo()) and
 * every change made in the braid panel is taken back into them (TakeFrom()).
 *
 * Sizes are in millimetres; 0 means "from the rules" (the clearance for the lane gap, the net
 * class's track width, the rules' via), so a project that never touched them follows its rules
 * as they change.
 */
class BRAID_SETTINGS : public NESTED_SETTINGS
{
public:
    /// The section's path in the project file.
    static constexpr const char* PATH = "board.braid";

    BRAID_SETTINGS( JSON_SETTINGS* aParent, const std::string& aPath = PATH );

    /// Every value back to its default (from the rules).
    void Reset();

    /// Hand every value to aPlacer (no edit steps when it is not editing).
    void ApplyTo( PNS::BRAID_PLACER& aPlacer ) const;

    /// Take every value aPlacer is asked for.  True when anything changed.
    bool TakeFrom( const PNS::BRAID_PLACER& aPlacer );

    bool operator==( const BRAID_SETTINGS& aOther ) const;

    double m_laneGap;       ///< mm; 0: the clearance.
    double m_trackWidth;    ///< mm; 0: the net class's.
    double m_viaDiameter;   ///< mm; 0: the rules'.
    double m_viaDrill;      ///< mm; 0: the rules'.
    double m_rampSlope;     ///< Where lanes spread, the outermost one's rise over run; 1 is
                            ///< 45 degrees.
    bool   m_uniformPitch;  ///< One pitch throughout.
    bool   m_commitLeftOut; ///< Accept commits the nets left out too, as dead-end stubs.
    double m_minBendRadius; ///< mm; 0: the bundle's own (half its width plus a pitch).
    double m_crossingSlope; ///< How steeply nets cross lanes in a stage, a fraction of what the
                            ///< spacing allows; 0.9 (the shortest crossing) by default.
    double m_crossingLead;  ///< mm of straight lead before and after a stage's vias; 0: none.
    int    m_fanStyle;      ///< 0 curved, 1 45 degrees (BRAID_FAN_PARAMS::STYLE).
    double m_fanMinRadius;  ///< mm; 0: the body's own (one track pitch).
    double m_fanStagger;    ///< BRAID_FAN_PARAMS::m_deltaStagger.
    double m_fanHandle;     ///< BRAID_FAN_PARAMS::m_handle.
    double m_fanPadRun;     ///< mm; BRAID_FAN_PARAMS::m_padRun.
    bool   m_peelOffs;      ///< Nets leave along the way (on by default).
    int    m_narrowing;     ///< 0 close ranks (the far edge straight), 1 fixed lanes.
    double m_peelLength;    ///< mm between same-side exits; 0: three track pitches.
    int    m_throughViasOnly; ///< -1 as the board (the default), 0 blind and buried allowed,
                              ///< 1 through vias only.
    double m_destinationReach; ///< mm: how near the spine a destination pad lies; 12 by default.

    // Pad entry (BRAID_FAN_PARAMS), each its default to start with
    bool   m_viaFan;
    int    m_viaFanRows;
    double m_viaFanMargin;      ///< mm.
    int    m_viaFanShifts;
    int    m_viaFanCandidates;
    int    m_escapeSpots;
    bool   m_viaInPad;
    bool   m_facingRows;
    bool   m_arcs;              ///< The copper as arcs and lines where it curves (on), or chords.

    // A row alongside the spine's last stretch (PEEL_PARAMS)
    bool   m_rowAlongside;
    int    m_rowPads;
    double m_rowAngle;          ///< Degrees.
};

#endif // BRAID_SETTINGS_H
