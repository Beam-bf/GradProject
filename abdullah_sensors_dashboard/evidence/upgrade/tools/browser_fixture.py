"""Browser-only dashboard contract checks using a rotated synthetic grid."""
import argparse
from math import pi
from pathlib import Path

from playwright.sync_api import sync_playwright

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("html", type=Path, help="Dashboard index.html")
p.add_argument("--chromium", type=Path, help="Optional Chromium executable")
p.add_argument("--screenshot", type=Path, help="Optional synthetic fixture screenshot")
args = p.parse_args()
html = args.html.read_text()
event = {"event_id":"thermal-1","kind":"thermal","decision":"HAZARD",
         "timestamp":"2026-12-07T20:00:00.000Z","source":"thermal_ai","simulated":True,
         "frame_id":"map","robot_pose":None,"note":"Synthetic fixture"}
state = {
    "map":{"frame_id":"map","width":4,"height":3,"resolution":1,
           "origin":{"x":10,"y":20,"yaw":pi/2},"data":[0,100,0,-1,0,0,0,-1,-1,0,0,100],"revision":1},
    "map_mode":"Saved A* map","robot":{"x":9,"y":23,"yaw":pi/2},
    "path":[{"x":9,"y":21},{"x":9,"y":23}],"path_source":"saved A* route",
    "observations":[{"event_id":"thermal-1","x":9,"y":21,"yaw":0,"kind":"thermal","decision":"HAZARD"}],
    "health":{"thermal":{"state":"stale","age_s":3,"detail":"No new frames"},
              "gas":{"state":"fresh","age_s":0.2,"detail":"Demo source"}},
    "events":[{"event":event,"observation":{"x":9,"y":21,"yaw":0,"frame_id":"map"}}],
}
with sync_playwright() as w:
    options = {"executable_path": str(args.chromium)} if args.chromium else {}
    b = w.chromium.launch(args=["--no-sandbox","--disable-dev-shm-usage","--no-proxy-server"], **options)
    page = b.new_page(viewport={"width":1400,"height":1000}, device_scale_factor=1)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def route(r):
        if r.request.url.endswith("/state.json"):
            r.fulfill(json=state)
        else:
            r.fulfill(content_type="text/html", body=html)

    page.route("http://fixture.invalid/**", route)
    page.add_init_script("""window.measure=[];
        window.addEventListener("hazardscout-render", e => window.measure.push({
            ...e.detail, inserted:!!document.querySelector("[data-event-id=thermal-1]")
        }));""")
    page.goto("http://fixture.invalid/")
    hazard = page.locator("[data-event-id=thermal-1]")
    hazard.wait_for()
    assert page.locator("#mapInfo").inner_text().startswith("Saved A* map")
    assert page.locator("#pathInfo").inner_text() == "2 nav points · saved A* route"
    assert page.locator(".health-state").all_text_contents()[:2] == ["stale","fresh"]
    assert page.locator("#markerInfo").inner_text().startswith("1 retained")
    pixels = page.evaluate("""() => {
        const c=document.querySelector("canvas"), w=c.clientWidth, h=c.clientHeight;
        const scale=Math.min((w-28)/4,(h-28)/3);
        const left=(w-4*scale)/2, top=(h-3*scale)/2;
        const at=(x,y)=>Array.from(c.getContext("2d").getImageData(Math.round(left+x*scale),
              Math.round(top+(3-y)*scale),1,1).data);
        return {marker:at(1,1),robot:at(3,1),occupied:at(1.5,.5),wrong_row:at(1.5,2.5)};
    }""")
    assert pixels == {"marker":[255,113,94,255],"robot":[64,226,179,255],
                      "occupied":[41,45,51,255],"wrong_row":[233,237,243,255]}, pixels
    page.wait_for_timeout(700)
    marks = page.evaluate("window.measure")
    assert len(marks) == 1 and marks[0]["eventIds"] == ["thermal-1"] and marks[0]["inserted"], marks
    print("PASS: rotated map, ROS grid row order, robot, retained marker, path/health labels, single post-DOM event.")
    if args.screenshot:
        page.screenshot(path=str(args.screenshot))
    state["map"] = state["robot"] = None
    state["path"] = []
    page.locator("#mapEmpty").wait_for()
    assert hazard.is_visible()
    assert not errors, errors
    print("PASS: lost map is reported without removing the existing event.")
    b.close()
