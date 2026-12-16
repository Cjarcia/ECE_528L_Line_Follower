/**
 * @file print_tenth.c
 *
 * @brief Main source code for Print Tenth program.
 *
 * This file contains the main entry point and the implementation
 * of the Print_Tenth function that iterates from 10 to 51 and
 * prints a message every 10th iteration (10, 20, 30, 40, 50)
 * and a different message following the 10th iteration (11, 21,
 * 31, 41, 51).
 *
 * @author Cristian Garcia
 */

#include <stdio.h>

void Print_Tenth();

int main()
{
    Print_Tenth();
    return 0;
}

/**
 * @brief Iterates from 10 to 51. Prints one message on every 10th iteration
 *        and a different message on the iteration right after it.
 *
 * @return None
 */
void Print_Tenth()
{
    for (int i = 10; i <= 51; i++)
    {
        if (i % 10 == 0)
        {
            printf("Index %d: Every 10th iteration.\n", i);
        }
        else if (i % 10 == 1)
        {
            printf("Index %d: Following the 10th iteration.\n", i);
        }
    }
}
