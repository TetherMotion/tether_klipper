#pragma once

/**
 * @file GCodeExportBridge.hpp
 * @brief Bridge between the klippy G-code parser and the certified
 * export pipeline's passthrough command metadata.
 *
 * @details
 * Non-motion lines preserved by `PlanningSegmentBuilder` (fan/temperature
 * commands, Klipper `SET_*`/module commands, comments, action commands
 * like `G28`) currently carry only their verbatim text through
 * `PlanningCommand` → `PassthroughCommand` → `ExportedCommand`. This
 * bridge parses each preserved line with the klippy G-code parser
 * (`parseGcodeLine`, the same parser the klippy command executor uses)
 * and stores the full result — command word, comment, trailing text,
 * single-letter params and KEY=VALUE named params — in the command's
 * `parsed` field (`GCode::ParsedCommandLine`).
 *
 * The verbatim `text` remains authoritative for re-emission; `parsed`
 * is metadata for consumers that need to inspect or dispatch the
 * command (e.g. the klippy host recognising `SET_PRESSURE_ADVANCE`).
 *
 * Header-only: `klippy::parseGcodeLine` is itself header-inline, so
 * consumers need no additional link library beyond what they already
 * use for the G-code lexer.
 */

#include "GCodeParser.hpp"

#include "tether/gcode/ParsedCommandLine.hpp"

#include <optional>
#include <string_view>
#include <vector>

namespace tether::klipper::klippy {

/**
 * @brief Parse one raw command line with the klippy G-code parser and
 * convert the result to the pipeline-neutral `GCode::ParsedCommandLine`.
 * @param line Verbatim command line (comments are split off by the
 *        parser; the original line is preserved on the command's
 *        `text`/`comment` fields).
 * @return The parsed metadata, or `std::nullopt` for blank/comment-only
 *         lines that carry no command.
 */
inline std::optional<GCode::ParsedCommandLine>
parseExportCommandLine(std::string_view line)
{
    auto parsed = parseGcodeLine(line);
    if (!parsed.has_value())
        return std::nullopt;
    GCode::ParsedCommandLine out;
    out.code = parsed->code;
    out.comment = parsed->comment;
    out.text = parsed->text;
    out.params = parsed->params;
    out.namedParams = parsed->namedParams;
    return out;
}

/**
 * @brief Fill `parsed` on every command in @p commands that does not
 * already carry a structured parse, using `parseExportCommandLine`.
 *
 * Works on every passthrough command container in the export pipeline:
 * `GCode::PlanningCommand` (builder output), `tether::motion::
 * PassthroughCommand` (converter output) and `GCodeExport::ExportedCommand`
 * (export metadata/program) — all expose `text` and `parsed` members.
 * Lines that do not parse to a command (comments, blanks) leave
 * `parsed` empty.
 */
template <typename Command>
    requires requires(Command& c) { c.text; c.parsed; }
inline void attachParsedCommands(std::vector<Command>& commands)
{
    for (auto& c : commands) {
        if (!c.parsed.has_value())
            c.parsed = parseExportCommandLine(c.text);
    }
}

} // namespace tether::klipper::klippy
