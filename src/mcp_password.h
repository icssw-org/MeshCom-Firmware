// Password check of the remote switch message, wire form {mcp}xA0yaazppppp (N-01).
//
// The first 5 characters of the node password have to follow in this order; a shorter password has to match in full.
// Only 5 because the message is sent in clear text: the sender should not have to put a whole password on the air.
// Header-only and Arduino-free, tested in test/test_mcp_password.
#pragma once

#include <stddef.h>
#include <string.h>

#define MCP_PASSWORD_CHARS 5
#define MCP_PASSWORD_AT 12  // offset in the message text, right behind the last sequence digit

inline bool mcpPasswordAt(const char *text, const char *key, size_t keyLen)
{
    if (strncmp(text, key, keyLen) != 0)
        return false;
    return keyLen >= MCP_PASSWORD_CHARS || text[keyLen] == 0 || text[keyLen] == ' ';
}

// Where the message number "{NNN" starts that a personal message can end with; found: the first "{" behind the start.
// A "{" inside the password of a remote switch message is none: there only "{" and three digits at the very end count.
inline int mcpMessageNumberAt(const char *msg, int found)
{
    if (strncmp(msg, "{MCP}", 5) != 0 && strncmp(msg, "{mcp}", 5) != 0)
        return found;
    const size_t len = strlen(msg);
    if (len < MCP_PASSWORD_AT + 4 || msg[len - 4] != '{')
        return 0;
    for (size_t i = len - 3; i < len; i++)
        if (msg[i] < '0' || msg[i] > '9')
            return 0;
    return (int)(len - 4);
}

// msg: the whole message text. nodePasswd: as stored, padded with blanks to 14 characters.
inline bool mcpPasswordOk(const char *msg, const char *nodePasswd)
{
    size_t keyLen = strlen(nodePasswd);
    while (keyLen > 0 && nodePasswd[keyLen - 1] == ' ')
        keyLen--;
    if (keyLen == 0 || strlen(msg) <= MCP_PASSWORD_AT)
        return false;
    if (keyLen > MCP_PASSWORD_CHARS)
        keyLen = MCP_PASSWORD_CHARS;

    const char *given = msg + MCP_PASSWORD_AT;
    if (mcpPasswordAt(given, nodePasswd, keyLen))
        return true;

    // The sender takes two letters for the direction, so the second F of a typed "OFF" lands in front of the password
    const bool off = (msg[9] == 'O' || msg[9] == 'o') && (msg[10] == 'F' || msg[10] == 'f');
    return off && (given[0] == 'F' || given[0] == 'f') && mcpPasswordAt(given + 1, nodePasswd, keyLen);
}
