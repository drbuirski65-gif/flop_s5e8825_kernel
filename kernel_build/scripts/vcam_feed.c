#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <dirent.h>
#include <sys/stat.h>
#include <time.h>

#define VCAM_MAGIC 0x4d414356U
#define MAX_SLOTS  16

struct __attribute__((packed)) vcam_pkt_hdr {
    uint32_t magic;
    uint32_t slot;
    uint32_t total_bytes;
    uint32_t y_bytes;
};

struct slot_entry {
    uint32_t slot_id;
    uint32_t w;
    uint32_t h;
    uint32_t y_bytes;
    uint32_t total_bytes;
    uint8_t *data;
    size_t   file_size;
    size_t   num_frames;
    size_t   cur_frame;
};

static void generate_builtin_slots(const char *dir) {
    const uint32_t res[][3] = {
        {0, 1920, 1080},
        {1, 1280, 720},
        {2, 1440, 1080},
        {3, 1088, 1088},
        {4, 960,  720},
        {5, 720,  480},
        {6, 640,  480}
    };
    mkdir("/data/adb", 0755);
    mkdir(dir, 0755);

    for (size_t i = 0; i < sizeof(res)/sizeof(res[0]); i++) {
        uint32_t id = res[i][0], w = res[i][1], h = res[i][2];
        uint32_t y_sz = w * h;
        uint32_t uv_sz = y_sz / 2;
        uint32_t frame_sz = y_sz + uv_sz;
        char path[256];
        snprintf(path, sizeof(path), "%s/slot%u_%ux%u.nv12", dir, id, w, h);

        struct stat st;
        if (stat(path, &st) == 0 && st.st_size >= (off_t)frame_sz)
            continue;

        FILE *fp = fopen(path, "wb");
        if (!fp) continue;
        uint8_t *buf = malloc(frame_sz);
        if (!buf) { fclose(fp); continue; }

        for (int f = 0; f < 30; f++) {
            int cx = (int)(w / 2) + ((f < 15) ? (f - 7) : (22 - f));
            int cy = (int)(h / 2);
            int rx = (int)(w / 4);
            int ry = (int)(h / 3);
            for (uint32_t y = 0; y < h; y++) {
                uint8_t *row = buf + y * w;
                for (uint32_t x = 0; x < w; x++) {
                    int dx = (int)x - cx;
                    int dy = (int)y - cy;
                    long norm = (long)(dx * dx) * 1000L / (rx * rx + 1) +
                                (long)(dy * dy) * 1000L / (ry * ry + 1);
                    if (norm < 1000L) {
                        int shade = 165 - (int)(norm * 45L / 1000L);
                        row[x] = (uint8_t)shade;
                    } else {
                        int bg = 55 + (int)((y * 35U) / h);
                        row[x] = (uint8_t)bg;
                    }
                }
            }
            uint8_t *uv = buf + y_sz;
            for (uint32_t y = 0; y < h / 2; y++) {
                uint8_t *urow = uv + y * w;
                for (uint32_t x = 0; x < w / 2; x++) {
                    int dx = (int)(x * 2) - cx;
                    int dy = (int)(y * 2) - cy;
                    long norm = (long)(dx * dx) * 1000L / (rx * rx + 1) +
                                (long)(dy * dy) * 1000L / (ry * ry + 1);
                    if (norm < 1000L) {
                        urow[x * 2]     = 114;
                        urow[x * 2 + 1] = 148;
                    } else {
                        urow[x * 2]     = 128;
                        urow[x * 2 + 1] = 128;
                    }
                }
            }
            fwrite(buf, 1, frame_sz, fp);
        }
        free(buf);
        fclose(fp);
    }
}

static int load_slots(const char *dir, struct slot_entry *entries) {
    DIR *d = opendir(dir);
    if (!d) return 0;
    struct dirent *de;
    int count = 0;
    while ((de = readdir(d)) != NULL && count < MAX_SLOTS) {
        uint32_t id = 0, w = 0, h = 0;
        if (sscanf(de->d_name, "slot%u_%ux%u.nv12", &id, &w, &h) != 3)
            continue;
        if (id >= MAX_SLOTS || w == 0 || h == 0)
            continue;
        char path[256];
        snprintf(path, sizeof(path), "%s/%s", dir, de->d_name);
        FILE *fp = fopen(path, "rb");
        if (!fp) continue;
        fseek(fp, 0, SEEK_END);
        long fsz = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        uint32_t y_sz = w * h;
        uint32_t frame_sz = y_sz + (y_sz / 2);
        if (fsz < (long)frame_sz) { fclose(fp); continue; }
        uint8_t *buf = malloc((size_t)fsz);
        if (!buf) { fclose(fp); continue; }
        if (fread(buf, 1, (size_t)fsz, fp) != (size_t)fsz) {
            free(buf); fclose(fp); continue;
        }
        fclose(fp);
        entries[count].slot_id = id;
        entries[count].w = w;
        entries[count].h = h;
        entries[count].y_bytes = y_sz;
        entries[count].total_bytes = frame_sz;
        entries[count].data = buf;
        entries[count].file_size = (size_t)fsz;
        entries[count].num_frames = (size_t)fsz / frame_sz;
        entries[count].cur_frame = 0;
        count++;
    }
    closedir(d);
    return count;
}

int main(int argc, char **argv) {
    const char *slot_dir = (argc > 1) ? argv[1] : "/data/adb/vcam_slots";
    generate_builtin_slots(slot_dir);

    struct slot_entry entries[MAX_SLOTS];
    memset(entries, 0, sizeof(entries));
    int n = load_slots(slot_dir, entries);
    if (n <= 0) return 1;

    int fd = -1;
    while (fd < 0) {
        fd = open("/dev/vcam_inj", O_WRONLY);
        if (fd < 0) usleep(200000);
    }

    size_t max_pkt = sizeof(struct vcam_pkt_hdr) + (12 * 1024 * 1024);
    uint8_t *pkt = malloc(max_pkt);
    if (!pkt) return 1;

    struct timespec ts = { .tv_sec = 0, .tv_nsec = 33333333L };
    while (1) {
        for (int i = 0; i < n; i++) {
            struct slot_entry *e = &entries[i];
            struct vcam_pkt_hdr *hdr = (struct vcam_pkt_hdr *)pkt;
            hdr->magic = VCAM_MAGIC;
            hdr->slot = e->slot_id;
            hdr->total_bytes = e->total_bytes;
            hdr->y_bytes = e->y_bytes;
            const uint8_t *frame = e->data + (e->cur_frame * e->total_bytes);
            memcpy(pkt + sizeof(*hdr), frame, e->total_bytes);
            ssize_t wr = write(fd, pkt, sizeof(*hdr) + e->total_bytes);
            if (wr < 0) {
                close(fd);
                fd = open("/dev/vcam_inj", O_WRONLY);
            }
            e->cur_frame = (e->cur_frame + 1) % e->num_frames;
        }
        nanosleep(&ts, NULL);
    }
    return 0;
}
