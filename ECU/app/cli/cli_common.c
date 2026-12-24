/**
* @file cli_common.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief Helpers that read numbers, dates and times typed by the user.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <errno.h>
#include <stdlib.h>

bool cli_parse_int_range(const char *arg, int min_value, int max_value, int *value_out)
{
    char *end = NULL;
    long parsed;

    if((arg == NULL) || (value_out == NULL) || (min_value > max_value))
    {
        return false;
    }

    errno = 0;
    parsed = strtol(arg, &end, 10);
    if((errno == ERANGE) || (end == arg) || (end == NULL) || (*end != '\0') ||
       (parsed < (long)min_value) || (parsed > (long)max_value))
    {
        return false;
    }

    *value_out = (int)parsed;
    return true;
}

bool cli_parse_u32(const char *arg, int base, uint32_t *value_out)
{
    char *end = NULL;
    unsigned long parsed;

    if((arg == NULL) || (value_out == NULL) || (*arg == '\0') || (*arg == '-'))
    {
        return false;
    }

    errno = 0;
    parsed = strtoul(arg, &end, base);
    if((errno == ERANGE) || (end == arg) || (end == NULL) || (*end != '\0') ||
       (parsed > (unsigned long)UINT32_MAX))
    {
        return false;
    }

    *value_out = (uint32_t)parsed;
    return true;
}

bool cli_parse_datetime(const char *arg, int *month, int *day, int *year,
                        int *hour, int *minute, int *second)
{
    const int min_values[6] = {1, 1, 0, 0, 0, 0};
    const int max_values[6] = {12, 31, 99, 23, 59, 59};
    const char delimiters[6] = {'/', '/', '-', ':', ':', '\0'};
    int *outputs[6] = {month, day, year, hour, minute, second};
    const char *cursor = arg;

    if(arg == NULL)
    {
        return false;
    }

    for(size_t i = 0u; i < 6u; i++)
    {
        char *end = NULL;
        long parsed;

        if(outputs[i] == NULL)
        {
            return false;
        }

        errno = 0;
        parsed = strtol(cursor, &end, 10);
        if((errno == ERANGE) || (end == cursor) || (end == NULL) ||
           (parsed < (long)min_values[i]) || (parsed > (long)max_values[i]) ||
           (*end != delimiters[i]))
        {
            return false;
        }

        *outputs[i] = (int)parsed;
        if(delimiters[i] != '\0')
        {
            cursor = end + 1;
            if(*cursor == '\0')
            {
                return false;
            }
        }
    }

    return true;
}
