#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <time.h>

struct res_cfg { uint32_t idx, w, h; };
static const struct res_cfg cfgs[5] = {
    {0, 1920, 1080},
    {1, 1280, 960},
    {2, 1280, 720},
    {3, 960, 720},
    {4, 640, 480}
};

static int push_slot(uint32_t idx, uint32_t w, uint32_t h,
                     const uint8_t *nv12, size_t len)
{
    int fd = open("/dev/vcam_inj", O_WRONLY);
    if (fd < 0) return -1;
    size_t tot = 16 + len;
    uint8_t *buf = malloc(tot);
    if (!buf) { close(fd); return -1; }
    uint32_t hdr[4] = {idx, w, h, w};
    memcpy(buf, hdr, 16);
    memcpy(buf + 16, nv12, len);
    ssize_t wr = write(fd, buf, tot);
    free(buf);
    close(fd);
    return (wr == (ssize_t)tot) ? 0 : -1;
}

static void push_fallback(uint32_t tick)
{
    for (int i = 0; i < 5; i++) {
        uint32_t w = cfgs[i].w, h = cfgs[i].h;
        size_t ysz = (size_t)w * h, uvsz = ysz / 2;
        uint8_t *f = malloc(ysz + uvsz);
        if (!f) continue;
        memset(f, (uint8_t)(112 + (tick & 15)), ysz);
        memset(f + ysz, 128, uvsz);
        push_slot(cfgs[i].idx, w, h, f, ysz + uvsz);
        free(f);
    }
}

static int push_raw_file(const char *path, uint32_t idx,
                         uint32_t w, uint32_t h)
{
    size_t need = (size_t)w * h * 3 / 2;
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -1;
    uint8_t *buf = malloc(need);
    if (!buf) { close(fd); return -1; }
    size_t got = 0;
    while (got < need) {
        ssize_t r = read(fd, buf + got, need - got);
        if (r <= 0) break;
        got += (size_t)r;
    }
    close(fd);
    int rc = (got == need) ? push_slot(idx, w, h, buf, need) : -1;
    free(buf);
    return rc;
}

static const char *find_ffmpeg(void)
{
    const char *c[] = {
        "/data/adb/ffmpeg",
        "/data/data/com.termux/files/usr/bin/ffmpeg",
        "/system/bin/ffmpeg",
        "/vendor/bin/ffmpeg",
        NULL
    };
    for (int i = 0; c[i]; i++)
        if (access(c[i], X_OK) == 0) return c[i];
    return NULL;
}

static void stream_pipe(const char *ff, const char *src, int is_img)
{
    char cmd[1024];
    const char *lp = is_img ? "-loop 1 -re" : "-stream_loop -1 -re";
    size_t fsz = 1280 * 960 * 3 / 2;
    uint8_t *frm = malloc(fsz);
    if (!frm) return;
    snprintf(cmd, sizeof(cmd),
        "%s -hide_banner -loglevel error %s -i '%s' "
        "-vf scale=1280:960:force_original_aspect_ratio=increase,"
        "crop=1280:960 -pix_fmt nv12 -f rawvideo -",
        ff, lp, src);
    FILE *fp = popen(cmd, "r");
    if (!fp) { free(frm); return; }
    while (fread(frm, 1, fsz, fp) == fsz) {
        struct stat st;
        if (stat(src, &st) != 0) break;
        push_slot(1, 1280, 960, frm, fsz);
    }
    pclose(fp);
    free(frm);
}

int main(int argc, char **argv)
{
    const char *sdir = (argc > 1) ? argv[1] : "/data/adb/vcam_slots";
    uint32_t tick = 0;
    mkdir(sdir, 0755);
    while (1) {
        struct stat st;
        const char *ff = find_ffmpeg();
        if (ff && stat("/sdcard/vcam.mp4", &st) == 0) {
            stream_pipe(ff, "/sdcard/vcam.mp4", 0);
        } else if (ff && stat("/sdcard/vcam.jpg", &st) == 0) {
            stream_pipe(ff, "/sdcard/vcam.jpg", 1);
        } else if (ff && stat("/sdcard/vcam.png", &st) == 0) {
            stream_pipe(ff, "/sdcard/vcam.png", 1);
        } else if (stat("/sdcard/vcam.yuv", &st) == 0) {
            push_raw_file("/sdcard/vcam.yuv", 1, 1280, 960);
            usleep(33000);
        } else {
            int loaded = 0;
            for (int i = 0; i < 5; i++) {
                char sp[512];
                snprintf(sp, sizeof(sp), "%s/slot%d.nv12", sdir, i);
                if (push_raw_file(sp, cfgs[i].idx, cfgs[i].w, cfgs[i].h) == 0)
                    loaded++;
            }
            if (!loaded) push_fallback(tick++);
            usleep(100000);
        }
    }
    return 0;
}
