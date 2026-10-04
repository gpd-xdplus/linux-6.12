// SPDX-License-Identifier: GPL-2.0
/*
 * mtk-mdp RGBA scale/rotate test: RGBA32 in -> RGBA32 out over V4L2 m2m.
 * Build: aarch64-linux-gnu-gcc -O2 -static -o mdp_rgba_test mdp_rgba_test.c
 * Usage: mdp_rgba_test [-d /dev/video2] [-n frames] [-r rot] [-W w -H h]
 *                      [-w ow -h oh] [-o out.rgba]
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <linux/videodev2.h>

#define OUTQ V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
#define CAPQ V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE

static int fd;

static void die(const char *what)
{
	fprintf(stderr, "FAIL %s: %s\n", what, strerror(errno));
	exit(1);
}

static double now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void set_fmt(int type, int w, int h)
{
	struct v4l2_format f = { .type = type };

	f.fmt.pix_mp.width = w;
	f.fmt.pix_mp.height = h;
	f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_RGBA32;
	f.fmt.pix_mp.num_planes = 1;
	if (ioctl(fd, VIDIOC_S_FMT, &f))
		die("S_FMT");
	if (f.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_RGBA32 ||
	    f.fmt.pix_mp.width != (unsigned)w || f.fmt.pix_mp.height != (unsigned)h) {
		fprintf(stderr, "FAIL format refused: got %.4s %ux%u\n",
			(char *)&f.fmt.pix_mp.pixelformat, f.fmt.pix_mp.width,
			f.fmt.pix_mp.height);
		exit(1);
	}
}

static void *map_buf(int type, size_t *len)
{
	struct v4l2_requestbuffers rb = { .count = 1, .type = type,
					  .memory = V4L2_MEMORY_MMAP };
	struct v4l2_plane pl[1];
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .index = 0, .m.planes = pl, .length = 1 };
	void *p;

	if (ioctl(fd, VIDIOC_REQBUFS, &rb) || rb.count < 1)
		die("REQBUFS");
	if (ioctl(fd, VIDIOC_QUERYBUF, &b))
		die("QUERYBUF");
	*len = pl[0].length;
	p = mmap(NULL, pl[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
		 pl[0].m.mem_offset);
	if (p == MAP_FAILED)
		die("mmap");
	return p;
}

static void qbuf(int type, size_t used)
{
	struct v4l2_plane pl[1] = { { .bytesused = used } };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .index = 0, .m.planes = pl, .length = 1 };

	if (ioctl(fd, VIDIOC_QBUF, &b))
		die("QBUF");
}

static int dqbuf(int type)
{
	struct v4l2_plane pl[1];
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .m.planes = pl, .length = 1 };

	if (ioctl(fd, VIDIOC_DQBUF, &b))
		die("DQBUF");
	return !(b.flags & V4L2_BUF_FLAG_ERROR);
}

/* Pattern: R = x, G = y, B = 0x80 ^ (x+y), A = 0xff (low 8 bits). */
static uint32_t pat(int x, int y)
{
	return (x & 0xff) | (y & 0xff) << 8 | (0x80 ^ ((x + y) & 0xff)) << 16 |
	       0xffu << 24;
}

int main(int argc, char **argv)
{
	const char *dev = "/dev/video2", *dump = NULL;
	int iw = 1280, ih = 720, ow = 2560, oh = 1440, rot = 0, frames = 60;
	int c, i, ok = 1, bad = 0;
	size_t ilen, olen;
	uint32_t *in, *out;
	double t, sum = 0, mn = 1e9, mx = 0;
	struct v4l2_control ctl = { .id = V4L2_CID_ROTATE };

	while ((c = getopt(argc, argv, "d:n:r:W:H:w:h:o:")) != -1) {
		switch (c) {
		case 'd': dev = optarg; break;
		case 'n': frames = atoi(optarg); break;
		case 'r': rot = atoi(optarg); break;
		case 'W': iw = atoi(optarg); break;
		case 'H': ih = atoi(optarg); break;
		case 'w': ow = atoi(optarg); break;
		case 'h': oh = atoi(optarg); break;
		case 'o': dump = optarg; break;
		default: return 2;
		}
	}

	fd = open(dev, O_RDWR);
	if (fd < 0)
		die("open");
	ctl.value = rot;
	if (ioctl(fd, VIDIOC_S_CTRL, &ctl))
		die("S_CTRL rotate");
	set_fmt(OUTQ, iw, ih);
	set_fmt(CAPQ, ow, oh);
	in = map_buf(OUTQ, &ilen);
	out = map_buf(CAPQ, &olen);

	for (int y = 0; y < ih; y++)
		for (int x = 0; x < iw; x++)
			in[y * iw + x] = pat(x, y);

	int type = OUTQ;
	if (ioctl(fd, VIDIOC_STREAMON, &type))
		die("STREAMON out");
	type = CAPQ;
	if (ioctl(fd, VIDIOC_STREAMON, &type))
		die("STREAMON cap");

	for (i = 0; i < frames; i++) {
		memset(out, 0, 64);
		t = now_ms();
		qbuf(CAPQ, 0);
		qbuf(OUTQ, (size_t)iw * ih * 4);
		dqbuf(OUTQ);
		ok = dqbuf(CAPQ);
		t = now_ms() - t;
		if (!ok) {
			bad++;
			break;
		}
		sum += t;
		mn = t < mn ? t : mn;
		mx = t > mx ? t : mx;
	}
	if (bad) {
		printf("FAIL frame %d returned with ERROR flag (see dmesg)\n", i);
		return 1;
	}
	printf("frames %d %dx%d -> %dx%d rot %d: avg %.3f ms min %.3f max %.3f\n",
	       frames, iw, ih, ow, oh, rot, sum / frames, mn, mx);

	/* Sample: expected = nearest source pixel; report per-channel error. */
	int pts[][2] = { {0, 0}, {ow - 1, 0}, {0, oh - 1}, {ow - 1, oh - 1},
			 {ow / 2, oh / 2}, {ow / 3, oh / 4}, {ow - 7, oh / 2},
			 {417, 300}, {433, 900}, {1281, 77} };
	int maxerr = 0;

	for (i = 0; i < (int)(sizeof(pts) / sizeof(pts[0])); i++) {
		int x = pts[i][0], y = pts[i][1], sx, sy, ux, uy;
		uint32_t got, exp;

		if (x >= ow || y >= oh)
			continue;
		/* Undo rotation (clockwise) to pre-rotation coords ux,uy. */
		int pw = (rot == 90 || rot == 270) ? oh : ow;
		int ph = (rot == 90 || rot == 270) ? ow : oh;
		switch (rot) {
		case 90: ux = y; uy = ph - 1 - x; break;
		case 180: ux = pw - 1 - x; uy = ph - 1 - y; break;
		case 270: ux = pw - 1 - y; uy = x; break;
		default: ux = x; uy = y;
		}
		sx = (int)((long)ux * (iw - 1) * 2 / (pw - 1) + 1) / 2;
		sy = (int)((long)uy * (ih - 1) * 2 / (ph - 1) + 1) / 2;
		got = out[y * ow + x];
		exp = pat(sx, sy);
		int er = abs((int)(got & 0xff) - (int)(exp & 0xff));
		int eg = abs((int)(got >> 8 & 0xff) - (int)(exp >> 8 & 0xff));
		int e = er > eg ? er : eg;
		/* Pattern wraps every 256 px; ignore points at a wrap edge. */
		if ((sx & 0xff) > 250 || (sx & 0xff) < 5 ||
		    (sy & 0xff) > 250 || (sy & 0xff) < 5)
			e = 0;
		maxerr = e > maxerr ? e : maxerr;
		printf("px (%4d,%4d) got %08x expect~%08x (src %d,%d) err %d\n",
		       x, y, got, exp, sx, sy, e);
	}
	if (dump) {
		FILE *f = fopen(dump, "wb");

		if (f) {
			fwrite(out, 4, (size_t)ow * oh, f);
			fclose(f);
		}
	}
	printf("%s: max R/G error %d\n", maxerr <= 3 ? "PASS" : "FAIL", maxerr);
	return maxerr > 3;
}
