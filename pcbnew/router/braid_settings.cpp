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


BRAID_SETTINGS::BRAID_SETTINGS( JSON_SETTINGS* aParent, const std::string& aPath ) :
        NESTED_SETTINGS( "braid", braidSchemaVersion, aParent, aPath, false )
{
    Reset();

    m_params.emplace_back( new PARAM<double>( "lane_gap", &m_laneGap, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "track_width", &m_trackWidth, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "via_diameter", &m_viaDiameter, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "via_drill", &m_viaDrill, 0.0, 0.0, 100.0 ) );
    m_params.emplace_back( new PARAM<double>( "ramp_slope", &m_rampSlope, 1.0,
                                              PNS::BRAID_PLACER::MIN_RAMP_SLOPE,
                                              PNS::BRAID_PLACER::MAX_RAMP_SLOPE ) );
    m_params.emplace_back( new PARAM<bool>( "uniform_pitch", &m_uniformPitch, false ) );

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
}


void BRAID_SETTINGS::ApplyTo( PNS::BRAID_PLACER& aPlacer ) const
{
    aPlacer.SetLaneGap( pcbIUScale.mmToIU( m_laneGap ) );
    aPlacer.SetTrackWidth( pcbIUScale.mmToIU( m_trackWidth ) );
    aPlacer.SetViaDiameter( pcbIUScale.mmToIU( m_viaDiameter ) );
    aPlacer.SetViaDrill( pcbIUScale.mmToIU( m_viaDrill ) );
    aPlacer.SetRampSlope( m_rampSlope );
    aPlacer.SetUniformPitch( m_uniformPitch );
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

    return changed;
}


bool BRAID_SETTINGS::operator==( const BRAID_SETTINGS& aOther ) const
{
    return same( m_laneGap, aOther.m_laneGap ) && same( m_trackWidth, aOther.m_trackWidth )
           && same( m_viaDiameter, aOther.m_viaDiameter ) && same( m_viaDrill, aOther.m_viaDrill )
           && same( m_rampSlope, aOther.m_rampSlope ) && m_uniformPitch == aOther.m_uniformPitch;
}
