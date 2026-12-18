#!/usr/bin/env python3
"""Run scale_v4l2m2m against tools/fake_v4l2_scaler.c. Usage: filter-test.py FFMPEG FAKE.so WORKDIR"""
import os, re, subprocess, sys
ff, fake, work = sys.argv[1:4]
os.makedirs(work, exist_ok=True)
failed = 0
def check(name, ok, info=''):
    global failed
    failed += not ok
    print(('PASS ' if ok else 'FAIL ') + name, info if not ok else '', flush=True)
def run(vf, src='testsrc2=s=1920x1080:r=25', n=10, env=None, out='nv12', extra=(), timeout=60):
    stats = os.path.join(work, 'stats')
    if os.path.exists(stats): os.remove(stats)
    e = dict(os.environ, LD_PRELOAD=fake, FAKE_SCALER_STATS=stats, ASAN_OPTIONS='verify_asan_link_order=0:detect_leaks=1', **(env or {}))
    if os.environ.get('ASAN_LIB'): e['LD_PRELOAD'] = os.environ['ASAN_LIB'] + ':' + fake
    p = subprocess.run([ff, '-hide_banner', '-v', 'verbose', '-nostdin', '-f', 'lavfi', '-i', src, '-frames:v', str(n), '-vf', vf, *extra, '-f', 'rawvideo', '-pix_fmt', out, '-'],
                       env=e, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
    st = dict((k, int(v)) for k, v in re.findall(r'(\w+)=(-?\d+)', open(stats).read())) if os.path.exists(stats) else {}
    return p.returncode, p.stdout, p.stderr.decode(errors='replace'), st
def raw(src, n):
    p = subprocess.run([ff, '-v', 'error', '-nostdin', '-f', 'lavfi', '-i', src, '-frames:v', str(n), '-vf', 'format=nv12', '-f', 'rawvideo', '-'], stdout=subprocess.PIPE, env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0'))
    return p.stdout
def nearest(data, sw, sh, dw, dh):
    """What the emulator computes, done independently on the whole clip"""
    out = bytearray(); fs = sw * sh * 3 // 2
    cols = [x * sw // dw for x in range(dw)]; ccols = [x * (sw // 2) // (dw // 2) * 2 for x in range(dw // 2)]
    for f in range(len(data) // fs):
        b = data[f * fs:(f + 1) * fs]
        for y in range(dh):
            l = b[y * sh // dh * sw:][:sw]; out += bytes([l[c] for c in cols])
        for y in range(dh // 2):
            l = b[sw * sh + y * (sh // 2) // (dh // 2) * sw:][:sw]
            for c in ccols: out += l[c:c + 2]
    return bytes(out)
def clean(name, rc, err, st):
    check(name + ': exit 0, no sanitizer report', rc == 0 and 'Sanitizer' not in err, f'rc {rc}\n' + err[-3000:])
    check(name + ': every device closed', st.get('left_open') == 0, st)

S = 'testsrc2=s=1920x1080:r=25'
ref = nearest(raw(S, 3), 1920, 1080, 640, 360)
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360', n=3)
clean('memory to memory', rc, e, st); check('memory to memory: pixels', o == ref)
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360,hwdownload,format=nv12', n=3)
clean('memory to DRM PRIME', rc, e, st); check('memory to DRM PRIME: pixels', o == ref)
# the first instance exports, the second imports
A = nearest(raw(S, 12), 1920, 1080, 1280, 720); B = nearest(A, 1280, 720, 640, 360)
rc, o, e, st = run('format=nv12,scale_v4l2m2m=1280:720[a];[a]format=drm_prime,scale_v4l2m2m=640:360,format=nv12', n=12)
clean('DRM PRIME import', rc, e, st); check('DRM PRIME import: pixels', o == B)
check('DRM PRIME import: imported, not copied', st.get('imports', 0) >= 12 and 2 * st['imports'] == st['jobs'] and 'input imported' in e and 'copying them' not in e, st)
check('DRM PRIME import: mappings reused', 0 < st.get('mappings', 0) < 12, st)
# pitch that the importing device would not choose: visible width below the pitch -> copy
A = nearest(raw(S, 3), 1920, 1080, 1270, 720); B = nearest(A, 1270, 720, 640, 360)
v = 'format=nv12,scale_v4l2m2m=1270:720[a];[a]format=drm_prime,scale_v4l2m2m=640:360,format=nv12'
rc, o, e, st = run(v, n=3); clean('1270 wide', rc, e, st); check('1270 wide: pixels', o == B)
check('1270 wide: imported, the device has the same pitch', st.get('imports', 0) >= 3, st)
# 1290 wide: exported at a pitch of 1344, the device would use 1296 for it
A = nearest(raw(S, 3), 1920, 1080, 1290, 720); B = nearest(A, 1290, 720, 640, 360)
v = 'format=nv12,scale_v4l2m2m=1290:720[a];[a]format=drm_prime,scale_v4l2m2m=640:360%s,format=nv12'
P = {'FAKE_SCALER_CAP_ALIGN': '64'}
rc, o, e, st = run(v % '', n=3, env=P); clean('padded', rc, e, st); check('padded: pixels', o == B)
check('padded: copied, with a warning', st.get('imports') == 0 and 'copying them' in e, st)
rc, o, e, st = run(v % ':import_crop=1', n=3, env=dict(P, FAKE_SCALER_CROP='1')); clean('padded, crop', rc, e, st)
check('padded, crop: pixels', o == B); check('padded, crop: imported', st.get('imports', 0) >= 3, st)
rc, o, e, st = run(v % ':import_crop=1', n=3, env=P)
check('control: a driver that ignores the crop gives other pixels', rc == 0 and len(o) == len(B) and o != B, f'rc {rc}')
# several frames held downstream: the pool grows
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360', src='testsrc2=s=320x240:r=25', n=200)
clean('200 frames', rc, e, st); check('200 frames: buffers recycled', st.get('jobs', 0) >= 200 and st.get('creates') == 1, st)
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360,format=drm_prime,reverse,hwdownload,format=nv12', src='testsrc2=s=1920x1080:r=25:d=0.8', n=20)
if rc == 0: check('20 frames held: pool grows', st.get('creates', 0) >= 20, st)
else: check('20 frames held: pool grows', False, e[-1500:])
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360,format=drm_prime,reverse,hwdownload,format=nv12', n=60)
check('60 frames held: clean failure', rc != 0 and 'Sanitizer' not in e and 'another output buffer' in e, f'rc {rc} {st} ' + e[-1500:])
# missing device, odd sizes, ratio out of range, failures
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360', env={'FAKE_SCALER_ABSENT': '1'})
check('no device: fails before any frame', rc != 0 and not o and "No V4L2 device named 'apple-msr'" in e and 'refused' not in e, e[-1500:])
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360:device=other', env={})
check('other name: no node opened', rc != 0 and not st and 'refused' not in e, e[-800:])
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360:device=/dev/video7', n=2); clean('by path', rc, e, st)
rc, o, e, st = run('format=nv12,scale_v4l2m2m=641:361', n=2); check('odd size rounded: pixels', rc == 0 and o == nearest(raw(S, 2), 1920, 1080, 640, 360), e[-800:])
rc, o, e, st = run('format=nv12,scale_v4l2m2m=100:60', n=2); check('beyond 16:1: clean failure', rc != 0 and 'cannot scale' in e and 'Sanitizer' not in e, e[-800:])
import time
F = 640 * 360 * 3 // 2
ref10 = nearest(raw(S, 10), 1920, 1080, 640, 360); frames = lambda b: [b[i:i + F] for i in range(0, len(b), F)]
passthrough = ('-fps_mode', 'passthrough')
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360', src=S + ':d=0.4', extra=passthrough, env={'FAKE_SCALER_FAIL_AT': '4'})
clean('one failed job', rc, e, st)
check('one failed job: that frame is dropped, the others are right', frames(o) == [x for i, x in enumerate(frames(ref10)) if i != 3], (len(o) // F, e[-800:]))
rc, o, e, st = run('format=nv12,scale_v4l2m2m=640:360', src=S + ':d=0.4', extra=passthrough, env={'FAKE_SCALER_FAIL_FROM': '4'})
check('every job fails: gives up after 5', rc != 0 and e.count('failed to scale a frame') == 5 and len(o) == 3 * F and 'Sanitizer' not in e and st.get('left_open') == 0, (rc, len(o) // F, st, e[-1200:]))
for t, name in ((300, 'shorter'), (4000, 'longer')):
    t0 = time.time()
    rc, o, e, st = run(f'format=nv12,scale_v4l2m2m=640:360:timeout={t}', src=S + ':d=0.4', extra=passthrough, env={'FAKE_SCALER_HANG_AT': '4'}, timeout=60)
    dt = time.time() - t0
    clean(f'hung job, {name} timeout', rc, e, st)
    check(f'hung job, {name} timeout: one frame dropped, the others right, 2 s lost', frames(o) == [x for i, x in enumerate(frames(ref10)) if i != 3] and 2 <= dt < 12, (dt, len(o) // F, e[-800:]))
# a device that refuses dma-bufs: copied instead, nothing lost
A = nearest(raw(S, 3), 1920, 1080, 1280, 720); B = nearest(A, 1280, 720, 640, 360)
for how in ('1', '2'):
    rc, o, e, st = run('format=nv12,scale_v4l2m2m=1280:720[a];[a]format=drm_prime,scale_v4l2m2m=640:360,format=nv12', n=3, env={'FAKE_SCALER_NO_IMPORT': how})
    clean(f'import refused ({how})', rc, e, st); check(f'import refused ({how}): copied, pixels right', o == B and 'copying them' in e, e[-900:])
# a size change mid-stream sets the device up again
rc, o, e, st = run('format=nv12,scale_v4l2m2m=w=-2:h=360', n=4); clean('expression', rc, e, st)
check('expression: size', len(o) == 4 * 640 * 360 * 3 // 2, len(o))
if len(sys.argv) > 4:
    clip = sys.argv[4]
    def dec(args, env=None):
        e = dict(os.environ, ASAN_OPTIONS='verify_asan_link_order=0', LD_PRELOAD=os.environ.get('ASAN_LIB', '') + ':' + fake, **(env or {}))
        return subprocess.run([ff, '-v', 'error', '-nostdin', *args, '-f', 'rawvideo', '-pix_fmt', 'nv12', '-'], env=e, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    r = dec(['-i', clip, '-vf', 'format=nv12']); w, h = 1280 - 48, 720 - 24
    p = dec(['-apply_cropping', '0', '-i', clip, '-vf', 'format=nv12,scale_v4l2m2m=640:360'])
    n = len(r.stdout) // (w * h * 3 // 2)
    check('cropped frames: pixels', n > 0 and p.returncode == 0 and p.stdout == nearest(r.stdout, w, h, 640, 360), (n, p.returncode, len(p.stdout), p.stderr[-800:]))
print('failed:', failed); sys.exit(failed != 0)
