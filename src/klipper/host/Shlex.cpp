#include "tether/klipper/host/Shlex.hpp"

namespace tether::klipper::host {
namespace {

bool isSpace(char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
           c == '\v';
}

} // namespace

std::vector<std::string> shlexTokenize(std::string_view input)
{
    // POSIX shlex state machine (whitespace_split=True, commenters='#;').
    std::vector<std::string> tokens;
    std::string cur;
    bool inToken = false;   // a token has been started (even if empty)
    char quote = 0;         // '\'', '"', or 0
    size_t i = 0;
    const size_t n = input.size();

    auto flush = [&]() {
        if (inToken)
        {
            tokens.push_back(std::move(cur));
            cur.clear();
            inToken = false;
        }
    };

    while (i < n)
    {
        char c = input[i];

        if (quote == '\'')
        {
            // Single quotes: fully literal until closing '.
            if (c == '\'')
            {
                quote = 0;
                ++i;
            }
            else
            {
                cur += c;
                ++i;
            }
            continue;
        }

        if (quote == '"')
        {
            if (c == '"')
            {
                quote = 0;
                ++i;
                continue;
            }
            if (c == '\\' && i + 1 < n)
            {
                char e = input[i + 1];
                // In double quotes backslash only escapes " \ $ ` newline.
                if (e == '"' || e == '\\' || e == '$' || e == '`' ||
                    e == '\n')
                {
                    if (e != '\n')
                        cur += e;
                    i += 2;
                    continue;
                }
                // Otherwise the backslash is literal.
                cur += c;
                ++i;
                continue;
            }
            cur += c;
            ++i;
            continue;
        }

        // Unquoted state.
        if (isSpace(c))
        {
            flush();
            ++i;
            continue;
        }
        if (c == '#' || c == ';')
        {
            // Comment runs to end of input (single-line rawparams, but be
            // thorough anyway).
            flush();
            while (i < n && input[i] != '\n')
                ++i;
            continue;
        }
        if (c == '\'' || c == '"')
        {
            inToken = true;
            quote = c;
            ++i;
            continue;
        }
        if (c == '\\')
        {
            inToken = true;
            if (i + 1 < n)
            {
                char e = input[i + 1];
                if (e == '\n')
                {
                    i += 2; // line continuation: nothing emitted
                    continue;
                }
                cur += e;
                i += 2;
                continue;
            }
            // Trailing backslash at EOF: Python keeps it literal.
            cur += c;
            ++i;
            continue;
        }
        inToken = true;
        cur += c;
        ++i;
    }

    if (quote != 0)
        throw ShlexError("No closing quotation");
    flush();
    return tokens;
}

} // namespace tether::klipper::host
