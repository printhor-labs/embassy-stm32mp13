/* The SYSRAM, where the boot ROM loads the first image (128 KB) */
MEMORY
{
    RAM : ORIGIN = 0x2FFE0000, LENGTH = 128K
}
_stack_size = 16K;
