// SPDX-License-Identifier: GPL-2.0
/*
 * mtk-mdp NV12 -> RGBX test: the video-to-display-plane job, over V4L2 m2m.
 *
 * The source is a linear ramp in both axes (Y and Cr along x, Cb along y), so
 * any interpolating scaler leaves it exact away from the edges. Sampled output
 * pixels are checked against a BT.709 limited-range reference for clockwise
 * and counter-clockwise rotation; the smaller error names the convention.
 *
 * Build: aarch64-linux-gnu-gcc -O2 -static -o mdp_nv12_test mdp_nv12_test.c -lm
 * Usage: mdp_nv12_test [-d /dev/video2] [-r rot] [-W w -H h] [-w ow -h oh]
 *                      [-n frames]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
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
static int sw = 1280, sh = 720, ow = 720, oh = 1280, rot = 270;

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

/* The source pattern, evaluated anywhere (it is linear). */
static double pat_y(double x, double y) { return 16 + 200 * x / sw; }
static double pat_cb(double x, double y) { return 88 + 80 * y / sh; }
static double pat_cr(double x, double y) { return 98 + 60 * x / sw; }

static int clamp8(double v)
{
	return v < 0 ? 0 : v > 255 ? 255 : (int)lround(v);
}

/* BT.709 limited range to RGB. */
static void ref_rgb(double x, double y, int rgb[3])
{
	double yy = 1.164 * (pat_y(x, y) - 16);
	double cb = pat_cb(x, y) - 128, cr = pat_cr(x, y) - 128;

	rgb[0] = clamp8(yy + 1.793 * cr);
	rgb[1] = clamp8(yy - 0.213 * cb - 0.533 * cr);
	rgb[2] = clamp8(yy + 2.112 * cb);
}

/* Source position of output pixel (ox, oy) for a rotation and direction. */
static void src_pos(int ox, int oy, int r, int cw, double *x, double *y)
{
	int uw = (r == 90 || r == 270) ? oh : ow;
	int uh = (r == 90 || r == 270) ? ow : oh;
	int u = ox, v = oy;

	if (!cw && (r == 90 || r == 270))
		r = 360 - r;
	switch (r) {
	case 90:	/* clockwise: new(x, y) = old(y, H - 1 - x) */
		u = oy;
		v = uh - 1 - ox;
		break;
	case 180:
		u = uw - 1 - ox;
		v = uh - 1 - oy;
		break;
	case 270:
		u = uw - 1 - oy;
		v = ox;
		break;
	}
	*x = (u + 0.5) * sw / uw - 0.5;
	*y = (v + 0.5) * sh / uh - 0.5;
}

static void set_fmt(int type, unsigned int pf, int w, int h, int planes)
{
	struct v4l2_format f = { .type = type };

	f.fmt.pix_mp.width = w;
	f.fmt.pix_mp.height = h;
	f.fmt.pix_mp.pixelformat = pf;
	f.fmt.pix_mp.num_planes = planes;
	if (type == OUTQ) {
		f.fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709;
		f.fmt.pix_mp.quantization = V4L2_QUANTIZATION_LIM_RANGE;
	}
	if (ioctl(fd, VIDIOC_S_FMT, &f))
		die("S_FMT");
	if (f.fmt.pix_mp.pixelformat != pf || f.fmt.pix_mp.width != (unsigned)w ||
	    f.fmt.pix_mp.height != (unsigned)h) {
		fprintf(stderr, "FAIL format refused: got %.4s %ux%u\n",
			(char *)&f.fmt.pix_mp.pixelformat, f.fmt.pix_mp.width,
			f.fmt.pix_mp.height);
		exit(1);
	}
}

struct mapped {
	void *p[2];
	size_t len[2];
	unsigned int pitch[2];
	int planes;
};

static void map_buf(int type, int planes, struct mapped *m)
{
	struct v4l2_requestbuffers rb = { .count = 1, .type = type,
					  .memory = V4L2_MEMORY_MMAP };
	struct v4l2_plane pl[2] = { };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .length = planes, .m.planes = pl };
	struct v4l2_format f = { .type = type };

	if (ioctl(fd, VIDIOC_REQBUFS, &rb) || rb.count < 1)
		die("REQBUFS");
	if (ioctl(fd, VIDIOC_QUERYBUF, &b))
		die("QUERYBUF");
	if (ioctl(fd, VIDIOC_G_FMT, &f))
		die("G_FMT");
	m->planes = planes;
	for (int i = 0; i < planes; i++) {
		m->len[i] = pl[i].length;
		m->pitch[i] = f.fmt.pix_mp.plane_fmt[i].bytesperline;
		m->p[i] = mmap(NULL, pl[i].length, PROT_READ | PROT_WRITE,
			       MAP_SHARED, fd, pl[i].m.mem_offset);
		if (m->p[i] == MAP_FAILED)
			die("mmap");
	}
}

static void qbuf(int type, struct mapped *m)
{
	struct v4l2_plane pl[2] = { };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .length = m->planes, .m.planes = pl };

	for (int i = 0; i < m->planes; i++)
		pl[i].bytesused = m->len[i];
	if (ioctl(fd, VIDIOC_QBUF, &b))
		die("QBUF");
}

static int dqbuf(int type, int planes)
{
	struct v4l2_plane pl[2] = { };
	struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
				 .length = planes, .m.planes = pl };

	while (ioctl(fd, VIDIOC_DQBUF, &b)) {
		if (errno != EAGAIN)
			die("DQBUF");
		usleep(200);
	}
	return b.flags & V4L2_BUF_FLAG_ERROR;
}

int main(int argc, char **argv)
{
	const char *dev = "/dev/video2";
	int frames = 30, opt;
	struct mapped in, out;
	struct v4l2_control c;
	double t0, total = 0, worst = 0;

	while ((opt = getopt(argc, argv, "d:r:W:H:w:h:n:")) != -1) {
		switch (opt) {
		case 'd': dev = optarg; break;
		case 'r': rot = atoi(optarg); break;
		case 'W': sw = atoi(optarg); break;
		case 'H': sh = atoi(optarg); break;
		case 'w': ow = atoi(optarg); break;
		case 'h': oh = atoi(optarg); break;
		case 'n': frames = atoi(optarg); break;
		default: return 2;
		}
	}

	fd = open(dev, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		die("open");
	set_fmt(OUTQ, V4L2_PIX_FMT_NV12M, sw, sh, 2);
	set_fmt(CAPQ, V4L2_PIX_FMT_RGBX32, ow, oh, 1);
	c = (struct v4l2_control){ .id = V4L2_CID_ROTATE, .value = rot };
	if (ioctl(fd, VIDIOC_S_CTRL, &c))
		die("ROTATE");
	map_buf(OUTQ, 2, &in);
	map_buf(CAPQ, 1, &out);

	for (int y = 0; y < sh; y++)
		for (int x = 0; x < sw; x++)
			((uint8_t *)in.p[0])[y * in.pitch[0] + x] = clamp8(pat_y(x, y));
	for (int y = 0; y < sh / 2; y++)
		for (int x = 0; x < sw / 2; x++) {
			uint8_t *uv = (uint8_t *)in.p[1] + y * in.pitch[1] + 2 * x;
			/* Chroma sits between its luma pairs (MPEG-2 siting). */
			uv[0] = clamp8(pat_cb(2 * x, 2 * y + 0.5));
			uv[1] = clamp8(pat_cr(2 * x, 2 * y + 0.5));
		}

	int t = OUTQ;
	if (ioctl(fd, VIDIOC_STREAMON, &t))
		die("STREAMON out");
	t = CAPQ;
	if (ioctl(fd, VIDIOC_STREAMON, &t))
		die("STREAMON cap");

	for (int f = 0; f < frames; f++) {
		memset(out.p[0], 0, out.len[0]);
		t0 = now_ms();
		qbuf(OUTQ, &in);
		qbuf(CAPQ, &out);
		int err = dqbuf(OUTQ, 2) | dqbuf(CAPQ, 1);
		double dt = now_ms() - t0;

		if (err) {
			fprintf(stderr, "FAIL job error at frame %d\n", f);
			return 1;
		}
		total += dt;
		if (dt > worst)
			worst = dt;
	}
	printf("%dx%d NV12 -> %dx%d RGBX rot %d: %.2f ms mean, %.2f ms worst\n",
	       sw, sh, ow, oh, rot, total / frames, worst);

	/* 25 samples away from the edges, against both rotation directions. */
	int err_cw = 0, err_ccw = 0;
	for (int i = 1; i <= 5; i++)
		for (int k = 1; k <= 5; k++) {
			int ox = ow * i / 6, oy = oh * k / 6;
			uint8_t *px = (uint8_t *)out.p[0] + oy * out.pitch[0] + ox * 4;
			for (int cw = 0; cw <= 1; cw++) {
				double x, y;
				int ref[3], e = 0;

				src_pos(ox, oy, rot, cw, &x, &y);
				ref_rgb(x, y, ref);
				for (int ch = 0; ch < 3; ch++)
					e = fmax(e, abs(px[ch] - ref[ch]));
				if (cw)
					err_cw = fmax(err_cw, e);
				else
					err_ccw = fmax(err_ccw, e);
			}
			if (getenv("MDP_VERBOSE") && (i == k || i + k == 6)) {
				double x, y;
				int r1[3], r0[3];

				src_pos(ox, oy, rot, 1, &x, &y);
				ref_rgb(x, y, r1);
				src_pos(ox, oy, rot, 0, &x, &y);
				ref_rgb(x, y, r0);
				printf("(%4d,%4d) got %3u %3u %3u  cw %3d %3d %3d  ccw %3d %3d %3d\n",
				       ox, oy, px[0], px[1], px[2], r1[0], r1[1], r1[2],
				       r0[0], r0[1], r0[2]);
			}
		}
	printf("max error: clockwise %d, counter-clockwise %d\n", err_cw, err_ccw);
	return (err_cw <= 4 || err_ccw <= 4) ? 0 : 3;
}
