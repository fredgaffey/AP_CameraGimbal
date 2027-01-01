/* Preloaded into the web server and the camera app by test_gimbal_update.py. While the file
 * $FULL_DISK exists, the number in it is the free space left for gimbal update files. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/statvfs.h>
#include <unistd.h>

static long budget(void)
{
    const char *path = getenv("FULL_DISK");
    FILE *file = path ? fopen(path, "re") : NULL;
    long left = -1;
    if (!file) return -1;
    if (fscanf(file, "%ld", &left) != 1) left = -1;
    fclose(file);
    return left;
}
ssize_t write(int fd, const void *data, size_t size)
{
    static ssize_t (*real)(int, const void *, size_t);
    char link[40], path[4096];
    if (!real) real = (ssize_t (*)(int, const void *, size_t))dlsym(RTLD_NEXT, "write");
    snprintf(link, sizeof(link), "/proc/self/fd/%d", fd);
    const ssize_t length = readlink(link, path, sizeof(path) - 1);
    if (length > 0) {
        path[length] = 0;
        long left;
        if (strstr(path, "/gimbal-update/") && (left = budget()) >= 0) {
            if ((long)size > left) { errno = ENOSPC; return -1; }
            FILE *file = fopen(getenv("FULL_DISK"), "we");
            if (file) { fprintf(file, "%ld\n", left - (long)size); fclose(file); }
        }
    }
    return real(fd, data, size);
}
int statvfs(const char *path, struct statvfs *space)
{
    static int (*real)(const char *, struct statvfs *);
    if (!real) real = (int (*)(const char *, struct statvfs *))dlsym(RTLD_NEXT, "statvfs");
    const int result = real(path, space);
    const long left = budget();
    if (!result && left >= 0 && strstr(path, "gimbal-update")) space->f_bavail = (unsigned long)left / space->f_frsize;
    return result;
}
int statvfs64(const char *path, struct statvfs64 *space) { return statvfs(path, (struct statvfs *)space); }
