// Scatola ESP32 + modulo TTL/RS-485 per gateway Airzone
// Lato -X: USB-C dell'ESP32 (centrata sulla scheda). Lato +X: uscita fili A/B.
// ESP32: entra con la USB nel foro, poi si spinge giù l'altra estremità
//        finché scatta sotto il gancio (appoggia su un dentino).
// TTL: quattro ganci sui lati lunghi (due per estremità), PCB alla stessa altezza dell'ESP32.
// Coperchio: due linguette a scatto sui lati lunghi.
// Stampa: base così com'è, coperchio così com'è (piatto sotto, labbro in alto).

part = "both";          // "base" | "lid" | "both" | "section"

// --- schede (misurate) ---
esp_L   = 51.5;   // PCB senza sporgenza USB
esp_usb = 1.8;    // sporgenza USB-C oltre il PCB
esp_W   = 28.6;
esp_H   = 23.2;   // altezza totale: fili schiacciati sotto + USB sopra
ttl_L   = 44.0;
ttl_W   = 14.0;
ttl_H   = 31.4;

pcb_t   = 1.6;
usbc_t  = 3.2;    // altezza presa USB-C
pcb_bot = esp_H - usbc_t - pcb_t;   // fondo PCB dal fondo interno (18.4)
usb_z   = pcb_bot + pcb_t + usbc_t/2; // centro USB-C (21.6)

// --- aperture ---
usb_w = 10.0;     // foro sulla presa (lo spinotto resta fuori)
usb_h = 4.6;
ab_w  = 9.0;      // asola fili A/B
ab_h  = 4.5;
ab_z  = 22.0;     // circa all'altezza dei morsetti

// --- scatola ---
wall    = 2.0;
floor_t = 2.0;
top_t   = 2.0;
tol     = 0.25;   // gioco labbro coperchio
lip_h   = 8.0;
lip_t   = 1.6;    // linguette più spesse
bump    = 0.75;   // sporgenza dente (interferenza = bump - tol = 0.5)
tab_w   = 14.0;
tab_pos = [0.27, 0.73];   // 2 linguette per lato lungo = 4 in tutto
vents   = true;
ears    = true;
ear_d   = 4.0;

esp_x0 = 0.3;                         // PCB dal lato USB
esp_y0 = 1.0;
gap    = 6.0;                         // fra ESP32 e TTL (fili + gancio)
ttl_side = 2.5;                       // TTL lontano dalla parete A/B
ttl_sideY = 3.5;                      // e dalla parete lunga (gancio)
clip_x = esp_x0 + esp_L + 0.2;        // faccia interna del gancio
arm_t  = 1.6;
clip_w = 8.0;

in_X = clip_x + arm_t + 1.4;
in_Y = esp_y0 + esp_W + gap + ttl_W + ttl_sideY;
in_Z = max(esp_H, ttl_H) + 1.0;
out_X = in_X + 2*wall;
out_Y = in_Y + 2*wall;
out_Z = in_Z + floor_t;
r_out = 3;
r_in  = r_out - wall/2;

esp_cy = esp_y0 + esp_W/2;
ttl_y0 = esp_y0 + esp_W + gap;
ttl_x0 = in_X - ttl_side - ttl_L;
ttl_cy = ttl_y0 + ttl_W/2;
bump_z = lip_h - 2.5;                 // faccia di ritenuta del dente, dal piano del coperchio

$fn = 48;

module rbox(x, y, z, r) {
  hull() for (i=[r, x-r], j=[r, y-r]) translate([i, j, 0]) cylinder(r=r, h=z);
}
module slotx(w, h, d) {               // asola arrotondata, asse lungo X
  rotate([0, 90, 0]) hull() for (s=[-1,1]) translate([0, s*(w-h)/2, 0]) cylinder(d=h, h=d, center=true);
}
module prism_y(pts, w) {              // profilo XZ estruso lungo Y (centrato)
  rotate([90, 0, 0]) linear_extrude(w, center=true) polygon(pts);
}

// ---------- incastri a scatto (coordinate interne) ----------
// origine = bordo della scheda; la scheda sta verso -x; il gancio verso +x.
// Entrambe le schede hanno pin uguali sotto: PCB alla stessa quota pcb_bot.
module snap(w) {
  hz = pcb_bot + pcb_t + 0.2;
  translate([-2.7, -w/2, 0]) cube([2.5, w, pcb_bot]);          // appoggio sotto il PCB
  translate([0.2, -w/2, 0]) cube([arm_t, w, hz + 2.5]);        // braccio flessibile
  prism_y([[0.2, hz], [0.2 - 1.2, hz], [0.2, hz + 2.5]], w);   // gancio con invito
}
// colonnine al centro sotto i PCB (lì sotto non ci sono pin né fili)
module posts() {
  for (f=[1/3, 2/3]) {
    translate([esp_x0 + f*esp_L, esp_cy, 0]) post();
    translate([ttl_x0 + f*ttl_L, ttl_cy, 0]) post();
  }
}
module post() {
  cylinder(d=7, h=1.5);                       // piede più largo per l'adesione
  cylinder(d=5, h=pcb_bot);
}

module clips() {
  posts();
  // ESP32 38 pin (2 file da 19, distanti 25.4, quasi fino agli angoli: niente fori)
  // 2 ganci sul lato antenna, fra le due file di pin
  for (d=[-6, 6]) translate([esp_x0 + esp_L, esp_cy + d, 0]) snap(6);
  // TTL: 4 ganci, 2 per lato lungo vicino alle estremità (lontani dai pin delle testate)
  for (f=[0.25, 0.75]) {
    translate([ttl_x0 + f*ttl_L, ttl_y0 + ttl_W, 0]) rotate(90) snap(6);
    translate([ttl_x0 + f*ttl_L, ttl_y0, 0]) rotate(-90) snap(6);
  }
}

module base() {
  difference() {
    union() {
      rbox(out_X, out_Y, out_Z, r_out);
      if (ears) for (i=[-7, out_X+7]) hull() {
        translate([i, out_Y/2, 0]) cylinder(d=10, h=floor_t+1);
        translate([i<0 ? 0 : out_X-1, out_Y/2-5, 0]) cube([1, 10, floor_t+1]);
      }
    }
    translate([wall, wall, floor_t]) rbox(in_X, in_Y, out_Z, r_in);
    // USB-C
    translate([wall/2, wall+esp_cy, floor_t+usb_z]) slotx(usb_w, usb_h, wall+2);
    // fili A/B
    translate([out_X-wall/2, wall+ttl_cy, floor_t+ab_z]) slotx(ab_w, ab_h, wall+2);
    // sedi delle linguette del coperchio (lati lunghi)
    for (y=[wall - 1.0, out_Y - wall - 0.1], t=tab_pos)
      translate([wall + tol + t*(in_X-2*tol) - (tab_w+2)/2, y, out_Z - bump_z - 2.2]) cube([tab_w+2, 1.1, 2.8]);
    // tacca per aprire
    translate([out_X - wall - 1, out_Y/2 - 5, out_Z - 1.2]) cube([wall + 2, 10, 2]);
    if (ears) for (i=[-7, out_X+7]) translate([i, out_Y/2, -1]) cylinder(d=ear_d, h=10);
  }
  translate([wall, wall, floor_t]) clips();
}

module tooth(pts) {                   // profilo (y,z) estruso lungo X
  rotate([90, 0, 90]) linear_extrude(tab_w - 1, center=true) polygon(pts);
}

module lid() {
  lx = in_X - 2*tol; ly = in_Y - 2*tol;
  difference() {
    union() {
      rbox(out_X, out_Y, top_t, r_out);
      translate([wall+tol, wall+tol, top_t]) {
        difference() {
          rbox(lx, ly, lip_h, r_in);
          translate([lip_t, lip_t, -1]) rbox(lx-2*lip_t, ly-2*lip_t, lip_h+2, max(0.5, r_in-lip_t));
        }
        // denti a dente di sega: invito lungo verso l'estremità, ritenuta ripida verso il piano
        for (t=tab_pos) translate([t*lx, 0, 0]) {
          tooth([[0, bump_z-0.45], [-bump, bump_z], [0, bump_z+2.0]]);
          translate([0, ly, 0]) tooth([[0, bump_z-0.45], [bump, bump_z], [0, bump_z+2.0]]);
        }
      }
    }
    // tagli che liberano le linguette
    translate([wall+tol, wall+tol, top_t + 1.0])
      for (y=[-1, ly-lip_t-1], t=tab_pos, s=[-1,1])
        translate([t*lx + s*(tab_w/2+0.5) - 0.5, y, 0]) cube([1.0, lip_t+2, lip_h]);
    if (vents) for (k=[0:5]) translate([out_X*0.2 + k*(out_X*0.6/5), out_Y/2, -1])
      hull() for (s=[-1,1]) translate([0, s*out_Y*0.28, 0]) cylinder(d=2, h=top_t+2);
  }
}

if (part == "base") base();
else if (part == "lid") lid();
else if (part == "section") difference() {      // sezione sull'asse dell'ESP32, coperchio montato
  union() { base(); translate([0, out_Y, out_Z + top_t]) rotate([180, 0, 0]) lid(); }
  translate([-20, wall + esp_cy, -5]) cube([out_X + 40, out_Y, 60]);
}
else if (part == "section_ttl") difference() {  // sezione trasversale al centro del TTL
  union() { base(); translate([0, out_Y, out_Z + top_t]) rotate([180, 0, 0]) lid(); }
  translate([wall + ttl_x0 + ttl_L/2, -20, -5]) cube([out_X, out_Y + 40, 60]);
}
else { base(); translate([0, out_Y + 10, 0]) lid(); }

echo(str("Esterno: ", out_X, " x ", out_Y, " x ", out_Z + top_t, " mm (alette escluse)"));
echo(str("PCB a ", pcb_bot, " mm dal fondo, USB-C centro a ", usb_z, " mm"));
