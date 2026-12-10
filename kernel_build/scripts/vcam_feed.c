#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <time.h>

static void get_req_res(uint32_t *w, uint32_t *h)
{
    char buf[64] = {0};
    int fd = open("/dev/vcam_inj", O_RDONLY);
    if (fd >= 0) {
        if (read(fd, buf, sizeof(buf) - 1) > 0) {
            uint32_t rw = 0, rh = 0;
            if (sscanf(buf, "%u %u", &rw, &rh) == 2 && rw >= 160 && rh >= 120) {
                *w = rw & ~1U;
                *h = rh & ~1U;
            }
        }
        close(fd);
    }
}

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

static void push_fallback(uint32_t w, uint32_t h, uint32_t tick)
{
    size_t ysz = (size_t)w * h, uvsz = ysz / 2;
    uint8_t *f = malloc(ysz + uvsz);
    if (!f) return;
    memset(f, (uint8_t)(112 + (tick & 15)), ysz);
    memset(f + ysz, 128, uvsz);
    push_slot(0, w, h, f, ysz + uvsz);
    push_slot(1, w, h, f, ysz + uvsz);
    free(f);
}

static const char *find_ffmpeg(void)
{
    const char *c[] = {
        "/data/adb/ffmpeg",
        "/data/data/com.termux/files/usr/bin/ffmpeg",
        "/system/bin/ffmpeg",
        NULL
    };
    for (int i = 0; c[i]; i++)
        if (access(c[i], X_OK) == 0) return c[i];
    return NULL;
}

static void stream_pipe(const char *ff, const char *src, int is_img)
{
    uint32_t w = 1280, h = 960;
    get_req_res(&w, &h);
    char cmd[1024];
    const char *lp = is_img ? "-loop 1 -re" : "-stream_loop -1 -re";
    size_t fsz = (size_t)w * h * 3 / 2;
    uint8_t *frm = malloc(fsz);
    if (!frm) return;
    snprintf(cmd, sizeof(cmd),
        "%s -hide_banner -loglevel error %s -i '%s' "
        "-vf scale=%u:%u:force_original_aspect_ratio=increase,"
        "crop=%u:%u -pix_fmt nv12 -f rawvideo -",
        ff, lp, src, w, h, w, h);
    FILE *fp = popen(cmd, "r");
    if (!fp) { free(frm); return; }
    while (fread(frm, 1, fsz, fp) == fsz) {
        struct stat st;
        uint32_t nw = w, nh = h;
        if (stat(src, &st) != 0) break;
        get_req_res(&nw, &nh);
        if (nw != w || nh != h) break;
        push_slot(0, w, h, frm, fsz);
        push_slot(1, w, h, frm, fsz);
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
        } else {
            uint32_t w = 1280, h = 960;
            get_req_res(&w, &h);
            push_fallback(w, h, tick++);
            usleep(66000);
        }
    }
    return 0;
}
