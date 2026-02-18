use minifb::{Key, Window, WindowOptions};
use rand::Rng;

pub const WIDTH: f32 = 1000.0;
pub const HEIGHT: f32 = 800.0;

pub const AVOID_FACTOR: f32 = 0.05;
pub const MATCHING_FACTOR: f32 = 0.05;
pub const CENTERING_FACTOR: f32 = 0.0005; 
pub const BIAS_INCREMENT: f32 = 0.01;   

pub const SEEING_RADIUS: f32 = 75.0;     
pub const SEPARATION_RADIUS: f32 = 20.0;

pub const SEEING_RADIUS_SQ: f32 = SEEING_RADIUS * SEEING_RADIUS;
pub const SEPARATION_RADIUS_SQ: f32 = SEPARATION_RADIUS * SEPARATION_RADIUS;

pub const MAXSPEED: f32 = 8.0;
pub const MINSPEED: f32 = 2.0;           

pub const MARGIN: f32 = 100.0;
pub const TURNFACTOR: f32 = 0.2;

#[derive(Clone, Copy)]
struct Boid {
    x: f32,
    y: f32,
    vx: f32,
    vy: f32,
    scout_group: i8,
}

fn main() {
    let number_of_boids = 200; 
    let mut rng = rand::thread_rng();
    let mut boids: Vec<Boid> = Vec::with_capacity(number_of_boids);

    for i in 0..number_of_boids {
        let scout_group = if i < number_of_boids / 10 { 1 } 
                          else if i < number_of_boids / 5 { -1 } 
                          else { 0 };

        boids.push(Boid {
            x: rng.gen_range(MARGIN..(WIDTH - MARGIN)),
            y: rng.gen_range(MARGIN..(HEIGHT - MARGIN)),
            vx: rng.gen_range(-2.0..2.0),
            vy: rng.gen_range(-2.0..2.0),
            scout_group,
        });
    }

    let mut window = Window::new(
        "Avian Boids Simulation",
        WIDTH as usize,
        HEIGHT as usize,
        WindowOptions::default(),
    ).unwrap();

    window.limit_update_rate(Some(std::time::Duration::from_micros(16600)));
    let mut buffer: Vec<u32> = vec![0; (WIDTH * HEIGHT) as usize];

    while window.is_open() && !window.is_key_down(Key::Escape) {
        update(&mut boids);

        buffer.fill(0x0A0A0A); 
        
        for boid in &boids {
            let color = 0xFFFFFF;

            draw_bird(&mut buffer, boid, color);
        }
        window.update_with_buffer(&buffer, WIDTH as usize, HEIGHT as usize).unwrap();
    }
}

fn draw_bird(buffer: &mut Vec<u32>, boid: &Boid, color: u32) {
    let x = boid.x;
    let y = boid.y;
    let speed = (boid.vx * boid.vx + boid.vy * boid.vy).sqrt();

    let ux = boid.vx / speed;
    let uy = boid.vy / speed;
    let rx = -uy; 
    let ry = ux;

    let mut plot = |px: f32, py: f32| {
        let draw_x = (x + px) as i32;
        let draw_y = (y + py) as i32;
        if draw_x >= 0 && draw_x < WIDTH as i32 && draw_y >= 0 && draw_y < HEIGHT as i32 {
            buffer[(draw_y as usize) * WIDTH as usize + (draw_x as usize)] = color;
        }
    };

    // Left wing: sweeps from center out-left, curving slightly back
    // Right wing: sweeps from center out-right, curving slightly back
    // Together they form a simple M / V silhouette
    let steps = 6;
    for side in [-1.0f32, 1.0f32] {
        for t in 0..=steps {
            let tf = t as f32 / steps as f32; // 0=center, 1=tip
            let span   = side * tf * 8.0;          // spread outward
            let sweep  = -tf * tf * 3.0;           // tips curve back
            let dip    = tf * tf * 2.0;            // slight M-dip upward then down
            plot(rx * span + ux * sweep, ry * span + uy * sweep + dip * side.signum());
        }
    }

    // Tiny body dot at center
    plot(0.0, 0.0);
    plot(ux, uy);
}
fn update(boids: &mut Vec<Boid>) {
    let snapshot = boids.clone();

    for i in 0..snapshot.len() {
        handle_separation(&snapshot, boids, i);
        handle_alignment(&snapshot, boids, i);
        handle_cohesion(&snapshot, boids, i);

        let b = &mut boids[i];

        if b.x < MARGIN { b.vx += TURNFACTOR; }
        if b.x > WIDTH - MARGIN { b.vx -= TURNFACTOR; }
        if b.y < MARGIN { b.vy += TURNFACTOR; }
        if b.y > HEIGHT - MARGIN { b.vy -= TURNFACTOR; }

        apply_bias(b);
        update_speed(b);

        b.x += b.vx;
        b.y += b.vy;
    }
}

fn handle_separation(snapshot: &Vec<Boid>, boids: &mut Vec<Boid>, i: usize) {
    let mut close_dx = 0.0;
    let mut close_dy = 0.0;
    let self_b = &snapshot[i];

    for (j, other) in snapshot.iter().enumerate() {
        if i == j { continue; }
        let dx = self_b.x - other.x;
        let dy = self_b.y - other.y;
        if dx*dx + dy*dy < SEPARATION_RADIUS_SQ {
            close_dx += dx;
            close_dy += dy;
        }
    }
    boids[i].vx += close_dx * AVOID_FACTOR;
    boids[i].vy += close_dy * AVOID_FACTOR;
}

fn handle_alignment(snapshot: &Vec<Boid>, boids: &mut Vec<Boid>, i: usize) {
    let mut vx_avg = 0.0;
    let mut vy_avg = 0.0;
    let mut count = 0;
    let self_b = &snapshot[i];

    for (j, other) in snapshot.iter().enumerate() {
        if i == j { continue; }
        let dx = self_b.x - other.x;
        let dy = self_b.y - other.y;
        if dx*dx + dy*dy < SEEING_RADIUS_SQ {
            vx_avg += other.vx;
            vy_avg += other.vy;
            count += 1;
        }
    }

    if count > 0 {
        vx_avg /= count as f32;
        vy_avg /= count as f32;
        boids[i].vx += (vx_avg - boids[i].vx) * MATCHING_FACTOR;
        boids[i].vy += (vy_avg - boids[i].vy) * MATCHING_FACTOR;
    }
}

fn handle_cohesion(snapshot: &Vec<Boid>, boids: &mut Vec<Boid>, i: usize) {
    let mut x_avg = 0.0;
    let mut y_avg = 0.0;
    let mut count = 0;
    let self_b = &snapshot[i];

    for (j, other) in snapshot.iter().enumerate() {
        if i == j { continue; }
        let dx = self_b.x - other.x;
        let dy = self_b.y - other.y;
        if dx*dx + dy*dy < SEEING_RADIUS_SQ {
            x_avg += other.x;
            y_avg += other.y;
            count += 1;
        }
    }

    if count > 0 {
        x_avg /= count as f32;
        y_avg /= count as f32;
        boids[i].vx += (x_avg - boids[i].x) * CENTERING_FACTOR;
        boids[i].vy += (y_avg - boids[i].y) * CENTERING_FACTOR;
    }
}

fn apply_bias(boid: &mut Boid) {
    if boid.scout_group == 1 {
        boid.vx = (1.0 - BIAS_INCREMENT) * boid.vx + (BIAS_INCREMENT * 1.0);
    } else if boid.scout_group == -1 {
        boid.vx = (1.0 - BIAS_INCREMENT) * boid.vx + (BIAS_INCREMENT * -1.0);
    }
}

fn update_speed(boid: &mut Boid) {
    let speed = (boid.vx * boid.vx + boid.vy * boid.vy).sqrt();
    if speed > MAXSPEED {
        boid.vx = (boid.vx / speed) * MAXSPEED;
        boid.vy = (boid.vy / speed) * MAXSPEED;
    } else if speed < MINSPEED {
        boid.vx = (boid.vx / speed) * MINSPEED;
        boid.vy = (boid.vy / speed) * MINSPEED;
    }
}