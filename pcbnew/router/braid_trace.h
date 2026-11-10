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

#ifndef BRAID_TRACE_H
#define BRAID_TRACE_H

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <wx/string.h>

/**
 * The braid router's trace, in every build (wxLogTrace compiles out of Release builds).
 *
 * Off unless the environment variable BRAID_TRACE is set when KiCad starts:
 *
 *   BRAID_TRACE=1 (or "stderr", or empty)   lines go to stderr
 *   BRAID_TRACE=/some/file.log              lines are appended to that file
 *
 * Off, a trace line costs one test of a cached flag; its arguments are not even formatted.
 * Each line carries the milliseconds since the first one and is flushed as it is written.
 */
namespace BRAID_TRACE_DETAIL
{

inline FILE* Sink()
{
    static FILE* sink =
            []() -> FILE*
            {
                const char* value = std::getenv( "BRAID_TRACE" );

                if( !value )
                    return nullptr;

                if( !*value || !std::strcmp( value, "1" ) || !std::strcmp( value, "stderr" ) )
                    return stderr;

                FILE* file = std::fopen( value, "a" );
                return file ? file : stderr;
            }();

    return sink;
}


inline bool Enabled()
{
    static const bool enabled = Sink() != nullptr;
    return enabled;
}


inline void Write( const wxString& aLine )
{
    using CLOCK = std::chrono::steady_clock;

    static const CLOCK::time_point t0 = CLOCK::now();

    FILE* sink = Sink();

    if( !sink )
        return;

    const double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

    std::fprintf( sink, "[braid %10.1f] %s\n", ms, (const char*) aLine.utf8_str() );
    std::fflush( sink );
}

} // namespace BRAID_TRACE_DETAIL


/// A braid trace line, printf style as wxString::Format; nothing at all when BRAID_TRACE is unset.
#define BRAID_TRACE( ... )                                                                         \
    do                                                                                             \
    {                                                                                              \
        if( BRAID_TRACE_DETAIL::Enabled() )                                                        \
            BRAID_TRACE_DETAIL::Write( wxString::Format( __VA_ARGS__ ) );                          \
    } while( 0 )

#endif // BRAID_TRACE_H
