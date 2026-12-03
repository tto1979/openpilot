// tests for ../tici_rotator.c: the transform, raylib's call sequence, passthrough. run by test_tici_rotator.py
#include "tici_rotator.c"

#include <assert.h>
#include <fcntl.h>
#include <sys/mman.h>

static int make_buffer(size_t size, uint8_t **map) {
  int fd = memfd_create("buf", 0);
  assert(fd >= 0 && ftruncate(fd, (off_t)size) == 0);
  *map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  assert(*map != MAP_FAILED);
  return fd;
}

// the rotator's documented order, pixel by pixel: flip the source, then rotate clockwise
static uint32_t reference(const uint32_t *src, int w, int h, int rotate, int vflip, int hflip, int r, int c) {
  int fr, fc;
  switch (rotate) {
    case 0: fr = r; fc = c; break;
    case 90: fr = h - 1 - c; fc = r; break;
    case 180: fr = h - 1 - r; fc = w - 1 - c; break;
    default: fr = c; fc = w - 1 - r; break;
  }
  int sr = vflip ? h - 1 - fr : fr;
  int sc = hflip ? w - 1 - fc : fc;
  return src[sr * w + sc];
}

static void set_formats(int w, int h, int rotate, int vflip, int hflip, int dest_pad) {
  int quarter = rotate % 180 != 0;
  rot.source = (struct v4l2_pix_format){.width = (uint32_t)w, .height = (uint32_t)h, .pixelformat = 0x34324241,
                                        .bytesperline = (uint32_t)w * 4, .sizeimage = (uint32_t)(w * h * 4)};
  uint32_t dw = (uint32_t)(quarter ? h : w), dh = (uint32_t)(quarter ? w : h);
  rot.dest = (struct v4l2_pix_format){.width = dw, .height = dh, .pixelformat = 0x34324241,
                                      .bytesperline = dw * 4 + (uint32_t)dest_pad, .sizeimage = (dw * 4 + (uint32_t)dest_pad) * dh};
  rot.have_source = rot.have_dest = 1;
  rot.rotate = rotate;
  rot.vflip = vflip;
  rot.hflip = hflip;
}

static int qbuf(int fd, int type, int index, int buffer_fd, size_t length) {
  struct v4l2_buffer b = {.type = (uint32_t)type, .memory = V4L2_MEMORY_USERPTR, .index = (uint32_t)index,
                          .m.userptr = (unsigned long)buffer_fd, .length = (uint32_t)length, .bytesused = (uint32_t)length};
  return ioctl(fd, VIDIOC_QBUF, &b);
}

static int dqbuf(int fd, int type, struct v4l2_buffer *out) {
  *out = (struct v4l2_buffer){.type = (uint32_t)type, .memory = V4L2_MEMORY_USERPTR};
  return ioctl(fd, VIDIOC_DQBUF, out);
}

int main(void) {
  // a stand-in rotator: a character device whose number is the rotator's
  int rotator = open("/dev/null", O_RDWR);
  struct stat st;
  assert(rotator >= 0 && fstat(rotator, &st) == 0);
  rot.rotator = st.st_rdev;
  rot.rotator_known = 1;

  // every transform, at sizes that leave partial tiles, and a padded destination
  int sizes[][2] = {{37, 23}, {64, 32}, {70, 33}};
  for (size_t s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
    int w = sizes[s][0], h = sizes[s][1];
    for (int rotate = 0; rotate < 360; rotate += 90) {
      for (int flips = 0; flips < 4; flips++) {
        int vflip = flips & 1, hflip = flips >> 1, pad = (flips == 3) ? 64 : 0;
        set_formats(w, h, rotate, vflip, hflip, pad);
        uint8_t *src, *dst;
        size_t src_size = (size_t)w * h * 4, dst_size = rot.dest.sizeimage;
        int src_fd = make_buffer(src_size, &src), dst_fd = make_buffer(dst_size, &dst);
        for (int i = 0; i < w * h; i++) ((uint32_t *)src)[i] = 0x10000000u + (uint32_t)i;
        forget_mappings();
        forget_queues();

        assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, 0, src_fd, src_size) == 0);
        assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, 1, dst_fd, dst_size) == 0);
        struct v4l2_buffer done;
        assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, &done) == 0);
        assert(done.index == 1 && !(done.flags & V4L2_BUF_FLAG_ERROR));
        assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, &done) == 0 && done.index == 0);

        for (uint32_t r = 0; r < rot.dest.height; r++) {
          for (uint32_t c = 0; c < rot.dest.width; c++) {
            uint32_t got;
            memcpy(&got, dst + r * rot.dest.bytesperline + c * 4, 4);
            uint32_t want = reference((const uint32_t *)src, w, h, rotate, vflip, hflip, (int)r, (int)c);
            if (got != want) {
              fprintf(stderr, "mismatch %dx%d rot %d v %d h %d at (%u, %u): %08x != %08x\n", w, h, rotate, vflip, hflip, r, c, got, want);
              return 1;
            }
          }
        }
        munmap(src, src_size);
        munmap(dst, dst_size);
        close(src_fd);
        close(dst_fd);
      }
    }
  }
  printf("transforms ok\n");

  // raylib's own calls on the comma three's panel: 1080x2160 portrait, landscape target, rotate 90 + vflip
  forget_mappings();
  forget_queues();
  set_formats(2160, 1080, 90, 1, 0, 0);
  uint8_t *target, *panel[2];
  size_t target_size = rot.source.sizeimage, panel_size = rot.dest.sizeimage;
  int target_fd = make_buffer(target_size, &target);
  int panel_fd[2] = {make_buffer(panel_size, &panel[0]), make_buffer(panel_size, &panel[1])};
  for (int i = 0; i < 2160 * 1080; i++) ((uint32_t *)target)[i] = (uint32_t)i;

  // nothing queued yet
  struct v4l2_buffer done;
  assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, &done) == -1 && errno == EAGAIN);

  struct timespec t0, t1;
  int frames = 40, back = 0;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  for (int f = 0; f < frames; f++) {
    assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, 0, target_fd, target_size) == 0);
    assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, back, panel_fd[back], panel_size) == 0);
    assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, &done) == 0);
    assert(done.index == (uint32_t)back && !(done.flags & V4L2_BUF_FLAG_ERROR));
    assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, &done) == 0);
    back ^= 1;
  }
  clock_gettime(CLOCK_MONOTONIC, &t1);
  double ms = ((double)(t1.tv_sec - t0.tv_sec) * 1e3 + (double)(t1.tv_nsec - t0.tv_nsec) / 1e6) / frames;

  // 90 + vflip is a transpose of the bottom-up target: the panel's row r, column c is the target's row c, column r
  for (int r = 0; r < 2160; r += 7) {
    for (int c = 0; c < 1080; c += 5) {
      uint32_t got;
      memcpy(&got, panel[0] + (size_t)r * rot.dest.bytesperline + (size_t)c * 4, 4);
      assert(got == (uint32_t)(c * 2160 + r));
    }
  }
  printf("raylib sequence ok, %.2f ms per 2160x1080 frame on this machine\n", ms);

  // a frame that doesn't fit the formats comes back as an error, which raylib reports
  assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, 0, target_fd, 4096) == 0);
  assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, panel_fd[0], panel_size) == 0);
  assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_CAPTURE, &done) == 0 && (done.flags & V4L2_BUF_FLAG_ERROR));
  assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, &done) == 0);

  // STREAMOFF (raylib's restart) drops what's queued, and goes on to the driver
  assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, 0, target_fd, target_size) == 0);
  int type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  assert(ioctl(rotator, VIDIOC_STREAMOFF, &type) == -1 && errno == ENOTTY);
  assert(dqbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, &done) == -1 && errno == EAGAIN);
  printf("errors and restarts ok\n");

  // anything else goes to the driver: /dev/zero isn't the rotator, and isn't asked twice
  int other = open("/dev/zero", O_RDWR);
  struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_USERPTR};
  assert(ioctl(other, VIDIOC_QBUF, &b) == -1 && errno == ENOTTY);
  assert(rot.n_others == 1);
  assert(ioctl(other, VIDIOC_DQBUF, &b) == -1 && errno == ENOTTY);
  assert(rot.n_others == 1);
  int pipefd[2];
  assert(pipe(pipefd) == 0);
  int avail = -1;
  assert(ioctl(pipefd[0], FIONREAD, &avail) == 0 && avail == 0);
  printf("passthrough ok\n");

  // TICI_HW_ROTATOR=1 leaves the rotator to the driver
  enabled = 0;
  assert(qbuf(rotator, V4L2_BUF_TYPE_VIDEO_OUTPUT, 0, target_fd, target_size) == -1 && errno == ENOTTY);
  printf("hardware opt-out ok\n");
  return 0;
}
