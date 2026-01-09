#include <stdio.h>

int main()
{
    const float flt = 3.6f;
    int flt_int = (int)flt;
    int neg_flt_int = (int)(-flt);
    printf("flt as int: %d\n", flt_int);
    printf("-flt as int: %d\n", neg_flt_int);
    return 0;
}