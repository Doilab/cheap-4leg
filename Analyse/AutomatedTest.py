#!/usr/bin/env python3
"""
Requests a web page repeatedly for a given number of minutes.

Usage:
    python3 poll_url.py MINUTES [URL] [--interval 10] [--timeout 5]

Examples:
    python3 poll_url.py 5                          # 5 min, http://192.168.4.1/, every 10 s
    python3 poll_url.py 30 http://192.168.4.1/wf   # 30 min on a specific path
    python3 poll_url.py 2 https://example.com --interval 5
"""
import argparse
import random
import time
import urllib.error
import urllib.request
from datetime import datetime

adress = [  "wf","wb","wl",
            "wr","tr","tl","tf",
            "klr","kfl","krl","kfr",
  ]

callAmount ={ "wf":0,"wb":0,"wl":0,
            "wr":0,"tr":0,"tl":0,"tf":0,
            "klr":0,"kfl":0,"krl":0,"kfr":0,
}


def request_once(url, timeout):
    """Returns (status, size_in_bytes, error_text). status is None on failure."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            body = resp.read()
            return resp.status, len(body), None
    except urllib.error.HTTPError as e:      # server answered with 4xx/5xx
        return e.code, 0, str(e)
    except Exception as e:                   # timeout, no route, refused, ...
        return None, 0, str(e)


def main():
    ap = argparse.ArgumentParser(description="Poll a URL for N minutes.")
    ap.add_argument("minutes", type=float, help="total duration in minutes")
    ap.add_argument("url", nargs="?", default="http://192.168.4.1/",
                    help="URL to request (default: http://192.168.4.1/)")
    ap.add_argument("--interval", type=float, default=10.0,
                    help="seconds between requests (default: 10)")
    ap.add_argument("--timeout", type=float, default=5.0,
                    help="request timeout in seconds (default: 5)")
    args = ap.parse_args()

    start = time.monotonic()
    end = start + args.minutes * 60
    ok = fail = 0
    latencies = []
    n = 0

    print(f"Polling {args.url} every {args.interval:g}s for {args.minutes:g} min "
          f"(Ctrl+C to stop)")

    try:
        while True:
            n += 1
            t0 = time.monotonic()

            path = random.choice(adress)

            status, size, err = request_once(args.url + path, args.timeout)
            dt = time.monotonic() - t0
            stamp = datetime.now().strftime("%H:%M:%S")

            if status is not None and 200 <= status < 400:
                ok += 1
                latencies.append(dt)
                print(f"[{stamp}] #{n:<4} OK   {status}  {size:6d} B  {dt * 1000:7.1f} ms")
                callAmount[path] += 1
            else:
                fail += 1
                print(f"[{stamp}] #{n:<4} FAIL {status or '---'}  {err}  ({dt * 1000:.0f} ms)")

            # fixed schedule (no drift): next slot = start + n * interval
            next_time = start + n * args.interval
            if next_time >= end:
                break
            time.sleep(max(0.0, next_time - time.monotonic()))
    except KeyboardInterrupt:
        print("\nStopped by user.")

    print("\n--- Summary ---")
    print(f"Requests: {ok + fail}   OK: {ok}   Failed: {fail}")
    if latencies:
        avg = sum(latencies) / len(latencies) * 1000
        print(f"Latency:  min {min(latencies) * 1000:.1f} ms   "
              f"avg {avg:.1f} ms   max {max(latencies) * 1000:.1f} ms")
    for p in adress:
        print(p + " : " + str(callAmount[p]))


if __name__ == "__main__":
    main()
