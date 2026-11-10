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

#include "braid_settings.h"

#include <cmath>

#include <base_units.h>
#include <settings/parameters.h>

#include "pns_braid_placer.h"

static const int braidSchemaVersion = 0;


/// Equal to well below a nanometre: millimetres through IU and back may differ in the last bit.
static bool same( double aA, double aB )
{
    return std::abs( aA - aB ) < 1e-9;
}


static bool same( bool aA, bool aB )
{
    return aA == aB;
}


static bool same( int aA, int aB )
{
    return aA == aB;
}


/// The destination reach by default, in mm.
static double defaultReach()
{
    return pcbIUScale.IUTomm( PNS::BRAID_PLACER::DEFAULT_DESTINATION_REACH );
}


BRAID_SETTINGS::BRAID_SETTINGS( JSON_SETTINGS* aParent, const std::string& aPath ) :
        NESTED_SETTINGS( "braid", braidSchemaVersion, aParent, aPath, false )
{
    const PNS::BRAID_FAN_PARAMS                         defaultFan;
    const PNS::BRAID_BUNDLE::PARAMS::PEEL_PARAMS defaultPeel;

    Reset();

    m_params.emplace_back( new PARAM<double>( "lane_gap", &m_laneGap, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "track_width", &m_trackWidth, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "via_diameter", &m_viaDiameter, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "via_drill", &m_viaDrill, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "ramp_slope", &m_rampSlope, 1.0,
                                              PNS::BRAID_PLACER::MIN_RAMP_SLOPE,
                                              PNS::BRAID_PLACER::MAX_RAMP_SLOPE ) );
    m_params.emplace_back( new PARAM<bool>( "uniform_pitch", &m_uniformPitch, false ) );
    m_params.emplace_back( new PARAM<bool>( "commit_left_out", &m_commitLeftOut, false ) );
    m_params.emplace_back( new PARAM<double>( "min_bend_radius", &m_minBendRadius, 0.0, 0.0,
                                              1000.0 ) );
    m_params.emplace_back( new PARAM<double>( "crossing_slope", &m_crossingSlope,
                                              PNS::BRAID_PLACER::MAX_CROSSING_SLOPE,
                                              PNS::BRAID_PLACER::MIN_CROSSING_SLOPE,
                                              PNS::BRAID_PLACER::MAX_CROSSING_SLOPE ) );
    m_params.emplace_back( new PARAM<double>( "crossing_lead", &m_crossingLead, 0.0, 0.0,
                                              100.0 ) );
    m_params.emplace_back( new PARAM<int>( "fan_style", &m_fanStyle, 0, 0, 1 ) );
    m_params.emplace_back( new PARAM<double>( "fan_min_radius", &m_fanMinRadius, 0.0, 0.0,
                                              100.0 ) );
    m_params.emplace_back( new PARAM<double>( "fan_stagger", &m_fanStagger,
                                              defaultFan.m_deltaStagger, 0.0,
                                              PNS::BRAID_PLACER::MAX_FAN_STAGGER ) );
    m_params.emplace_back( new PARAM<double>( "fan_handle", &m_fanHandle, defaultFan.m_handle,
                                              PNS::BRAID_PLACER::MIN_FAN_HANDLE,
                                              PNS::BRAID_PLACER::MAX_FAN_HANDLE ) );
    m_params.emplace_back( new PARAM<double>( "fan_pad_run", &m_fanPadRun, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<bool>( "peel_offs", &m_peelOffs, true ) );
    m_params.emplace_back( new PARAM<int>( "narrowing", &m_narrowing, 0, 0, 1 ) );
    m_params.emplace_back( new PARAM<double>( "peel_length", &m_peelLength, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<int>( "through_vias_only", &m_throughViasOnly, -1, -1, 1 ) );
    m_params.emplace_back( new PARAM<double>( "destination_reach", &m_destinationReach,
                                              defaultReach(), 0.0, 1000.0 ) );
    m_params.emplace_back( new PARAM<bool>( "via_fan", &m_viaFan, defaultFan.m_viaFan ) );
    m_params.emplace_back( new PARAM<int>( "via_fan_rows", &m_viaFanRows, defaultFan.m_viaFanRows,
                                           1, PNS::BRAID_PLACER::MAX_VIA_FAN_ROWS ) );
    m_params.emplace_back( new PARAM<double>( "via_fan_margin", &m_viaFanMargin,
                                              pcbIUScale.IUTomm( defaultFan.m_viaFanMargin ), 0.0,
                                              100.0 ) );
    m_params.emplace_back( new PARAM<int>( "via_fan_shifts", &m_viaFanShifts,
                                           defaultFan.m_viaFanShifts, 0,
                                           PNS::BRAID_PLACER::MAX_VIA_FAN_SHIFTS ) );
    m_params.emplace_back( new PARAM<int>( "via_fan_candidates", &m_viaFanCandidates,
                                           defaultFan.m_viaFanCandidates, 1,
                                           PNS::BRAID_PLACER::MAX_VIA_FAN_CANDIDATES ) );
    m_params.emplace_back( new PARAM<int>( "escape_spots", &m_escapeSpots,
                                           defaultFan.m_escapeSpots, 0,
                                           PNS::BRAID_PLACER::MAX_ESCAPE_SPOTS ) );
    m_params.emplace_back( new PARAM<bool>( "via_in_pad", &m_viaInPad, defaultFan.m_viaInPad ) );
    m_params.emplace_back( new PARAM<bool>( "facing_rows", &m_facingRows,
                                            defaultFan.m_facingRows ) );
    m_params.emplace_back( new PARAM<bool>( "arcs", &m_arcs, defaultFan.m_arcs ) );
    m_params.emplace_back( new PARAM<bool>( "row_alongside", &m_rowAlongside,
                                            defaultPeel.m_rowAlongside ) );
    m_params.emplace_back( new PARAM<int>( "row_pads", &m_rowPads, defaultPeel.m_rowPads, 2,
                                           1000 ) );
    m_params.emplace_back( new PARAM<double>( "row_angle", &m_rowAngle, defaultPeel.m_rowAngle,
                                              PNS::BRAID_PLACER::MIN_ROW_ANGLE,
                                              PNS::BRAID_PLACER::MAX_ROW_ANGLE ) );

    // The params exist only now: load them from the parent
    if( aParent )
        LoadFromFile();
}


void BRAID_SETTINGS::Reset()
{
    m_laneGap = 0.0;
    m_trackWidth = 0.0;
    m_viaDiameter = 0.0;
    m_viaDrill = 0.0;
    m_rampSlope = 1.0;
    m_uniformPitch = false;
    m_commitLeftOut = false;

    const PNS::BRAID_FAN_PARAMS defaultFan;

    m_minBendRadius = 0.0;
    m_crossingSlope = PNS::BRAID_PLACER::MAX_CROSSING_SLOPE;
    m_crossingLead = 0.0;
    m_fanStyle = 0;
    m_fanMinRadius = 0.0;
    m_fanStagger = defaultFan.m_deltaStagger;
    m_fanHandle = defaultFan.m_handle;
    m_fanPadRun = 0.0;
    m_peelOffs = true;
    m_narrowing = 0;
    m_peelLength = 0.0;
    m_throughViasOnly = -1;
    m_destinationReach = defaultReach();

    const PNS::BRAID_BUNDLE::PARAMS::PEEL_PARAMS defaultPeel;

    m_viaFan = defaultFan.m_viaFan;
    m_viaFanRows = defaultFan.m_viaFanRows;
    m_viaFanMargin = pcbIUScale.IUTomm( defaultFan.m_viaFanMargin );
    m_viaFanShifts = defaultFan.m_viaFanShifts;
    m_viaFanCandidates = defaultFan.m_viaFanCandidates;
    m_escapeSpots = defaultFan.m_escapeSpots;
    m_viaInPad = defaultFan.m_viaInPad;
    m_facingRows = defaultFan.m_facingRows;
    m_arcs = defaultFan.m_arcs;
    m_rowAlongside = defaultPeel.m_rowAlongside;
    m_rowPads = defaultPeel.m_rowPads;
    m_rowAngle = defaultPeel.m_rowAngle;
}


void BRAID_SETTINGS::ApplyTo( PNS::BRAID_PLACER& aPlacer ) const
{
    aPlacer.SetLaneGap( pcbIUScale.mmToIU( m_laneGap ) );
    aPlacer.SetTrackWidth( pcbIUScale.mmToIU( m_trackWidth ) );
    aPlacer.SetViaDiameter( pcbIUScale.mmToIU( m_viaDiameter ) );
    aPlacer.SetViaDrill( pcbIUScale.mmToIU( m_viaDrill ) );
    aPlacer.SetRampSlope( m_rampSlope );
    aPlacer.SetUniformPitch( m_uniformPitch );
    aPlacer.SetCommitLeftOut( m_commitLeftOut );
    aPlacer.SetMinBendRadius( pcbIUScale.mmToIU( m_minBendRadius ) );
    aPlacer.SetCrossingSlope( m_crossingSlope );
    aPlacer.SetCrossingLead( pcbIUScale.mmToIU( m_crossingLead ) );
    aPlacer.SetFanStyle( m_fanStyle == 1 ? PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE
                                         : PNS::BRAID_FAN_PARAMS::STYLE::CURVED );
    aPlacer.SetFanMinRadius( pcbIUScale.mmToIU( m_fanMinRadius ) );
    aPlacer.SetFanStagger( m_fanStagger );
    aPlacer.SetFanHandle( m_fanHandle );
    aPlacer.SetFanPadRun( pcbIUScale.mmToIU( m_fanPadRun ) );
    aPlacer.SetPeelOffs( m_peelOffs );
    aPlacer.SetNarrowing( m_narrowing == 1 ? PNS::BRAID_PLACER::NARROWING::FIXED
                                           : PNS::BRAID_PLACER::NARROWING::FAR_EDGE );
    aPlacer.SetPeelLength( pcbIUScale.mmToIU( m_peelLength ) );
    aPlacer.SetThroughViasOnly( m_throughViasOnly < 0 ? std::nullopt
                                                      : std::optional<bool>( m_throughViasOnly == 1 ) );
    aPlacer.SetDestinationReach( pcbIUScale.mmToIU( m_destinationReach ) );
    aPlacer.SetViaFan( m_viaFan );
    aPlacer.SetViaFanRows( m_viaFanRows );
    aPlacer.SetViaFanMargin( pcbIUScale.mmToIU( m_viaFanMargin ) );
    aPlacer.SetViaFanShifts( m_viaFanShifts );
    aPlacer.SetViaFanCandidates( m_viaFanCandidates );
    aPlacer.SetEscapeSpots( m_escapeSpots );
    aPlacer.SetViaInPad( m_viaInPad );
    aPlacer.SetFacingRows( m_facingRows );
    aPlacer.SetArcs( m_arcs );
    aPlacer.SetRowAlongside( m_rowAlongside );
    aPlacer.SetRowPads( m_rowPads );
    aPlacer.SetRowAngle( m_rowAngle );
}


bool BRAID_SETTINGS::TakeFrom( const PNS::BRAID_PLACER& aPlacer )
{
    auto mm =
            []( int aIU )
            {
                return pcbIUScale.IUTomm( aIU );
            };

    bool changed = false;

    auto take =
            [&]( auto& aValue, auto aNew )
            {
                changed |= !same( aValue, aNew );
                aValue = aNew;
            };

    take( m_laneGap, mm( aPlacer.LaneGap() ) );
    take( m_trackWidth, mm( aPlacer.TrackWidthAsked() ) );
    take( m_viaDiameter, mm( aPlacer.ViaDiameterAsked() ) );
    take( m_viaDrill, mm( aPlacer.ViaDrillAsked() ) );
    take( m_rampSlope, aPlacer.RampSlope() );
    take( m_uniformPitch, aPlacer.UniformPitch() );
    take( m_commitLeftOut, aPlacer.CommitLeftOut() );
    take( m_minBendRadius, mm( aPlacer.MinBendRadiusAsked() ) );
    take( m_crossingSlope, aPlacer.CrossingSlope() );
    take( m_crossingLead, mm( aPlacer.CrossingLead() ) );

    const PNS::BRAID_FAN_PARAMS& fan = aPlacer.FanParams();

    take( m_fanStyle, fan.m_style == PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE ? 1 : 0 );
    take( m_fanMinRadius, fan.m_minRadius > 0 ? mm( fan.m_minRadius ) : 0.0 );
    take( m_fanStagger, fan.m_deltaStagger );
    take( m_fanHandle, fan.m_handle );
    take( m_fanPadRun, mm( fan.m_padRun ) );
    take( m_peelOffs, aPlacer.PeelOffs() );
    take( m_narrowing, aPlacer.Narrowing() == PNS::BRAID_PLACER::NARROWING::FIXED ? 1 : 0 );
    take( m_peelLength, mm( aPlacer.PeelLengthAsked() ) );

    const std::optional<bool> through = aPlacer.ThroughViasOnlyAsked();

    take( m_throughViasOnly, through ? ( *through ? 1 : 0 ) : -1 );
    take( m_destinationReach, mm( aPlacer.DestinationReach() ) );
    take( m_viaFan, fan.m_viaFan );
    take( m_viaFanRows, fan.m_viaFanRows );
    take( m_viaFanMargin, mm( fan.m_viaFanMargin ) );
    take( m_viaFanShifts, fan.m_viaFanShifts );
    take( m_viaFanCandidates, fan.m_viaFanCandidates );
    take( m_escapeSpots, fan.m_escapeSpots );
    take( m_viaInPad, fan.m_viaInPad );
    take( m_facingRows, fan.m_facingRows );
    take( m_arcs, fan.m_arcs );
    take( m_rowAlongside, aPlacer.RowAlongside() );
    take( m_rowPads, aPlacer.RowPads() );
    take( m_rowAngle, aPlacer.RowAngle() );

    return changed;
}


bool BRAID_SETTINGS::operator==( const BRAID_SETTINGS& aOther ) const
{
    return same( m_laneGap, aOther.m_laneGap ) && same( m_trackWidth, aOther.m_trackWidth )
           && same( m_viaDiameter, aOther.m_viaDiameter ) && same( m_viaDrill, aOther.m_viaDrill )
           && same( m_rampSlope, aOther.m_rampSlope ) && m_uniformPitch == aOther.m_uniformPitch
           && m_commitLeftOut == aOther.m_commitLeftOut
           && same( m_minBendRadius, aOther.m_minBendRadius )
           && same( m_crossingSlope, aOther.m_crossingSlope )
           && same( m_crossingLead, aOther.m_crossingLead ) && m_fanStyle == aOther.m_fanStyle
           && same( m_fanMinRadius, aOther.m_fanMinRadius )
           && same( m_fanStagger, aOther.m_fanStagger ) && same( m_fanHandle, aOther.m_fanHandle )
           && same( m_fanPadRun, aOther.m_fanPadRun ) && m_peelOffs == aOther.m_peelOffs
           && m_narrowing == aOther.m_narrowing && same( m_peelLength, aOther.m_peelLength )
           && m_throughViasOnly == aOther.m_throughViasOnly
           && same( m_destinationReach, aOther.m_destinationReach )
           && m_viaFan == aOther.m_viaFan && m_viaFanRows == aOther.m_viaFanRows
           && same( m_viaFanMargin, aOther.m_viaFanMargin )
           && m_viaFanShifts == aOther.m_viaFanShifts
           && m_viaFanCandidates == aOther.m_viaFanCandidates
           && m_escapeSpots == aOther.m_escapeSpots && m_viaInPad == aOther.m_viaInPad
           && m_facingRows == aOther.m_facingRows && m_arcs == aOther.m_arcs
           && m_rowAlongside == aOther.m_rowAlongside
           && m_rowPads == aOther.m_rowPads && same( m_rowAngle, aOther.m_rowAngle );
}
