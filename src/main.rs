use eframe::egui;
use egui::{Color32, Pos2, Stroke, Vec2};
use egui_plot::{Line, Plot, PlotPoints};
use std::f64::consts::PI;
use std::io::Write;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};
use std::fs::File;

// ==========================================
// CONFIGURACIÓN CONSTANTE
// ==========================================
const WHEEL_ANGLES_DEG: [f64; 4] = [40.0, 140.0, 220.0, 320.0];
const MAX_DATA_POINTS: usize = 150;
const ENCODER_RESOLUTION: f64 = 4096.0;

// Paleta Sysmic
const COLOR_BG: Color32 = Color32::from_rgb(8, 10, 15);
const COLOR_PANEL: Color32 = Color32::from_rgb(30, 34, 46);
const COLOR_SYSMIC_BLUE: Color32 = Color32::from_rgb(0, 168, 232);
const COLOR_TEXT: Color32 = Color32::from_rgb(226, 232, 240);
const CHART_COLORS: [Color32; 4] = [
    Color32::from_rgb(0, 168, 232),   // Azul Sysmic
    Color32::from_rgb(0, 255, 204),   // Cyan
    Color32::from_rgb(255, 176, 0),   // Naranja/Amarillo
    Color32::from_rgb(255, 51, 102),  // Magenta
];

// ==========================================
// MENSAJES ENTRE HILO SERIAL Y GUI
// ==========================================
#[derive(Default, Clone)]
struct SensorDiag {
    i2c_ok: bool,
    zpos: u16,
    mpos: u16,
    mang: u16,
    status_reg: u8,  // bits: MD(5), ML(4), MH(3)
    agc: u8,
    magnitude: u16,
}

#[derive(Default, Clone)]
struct DiagData {
    sensors: [SensorDiag; 4],
}

enum SerialMessage {
    Telemetry([u16; 4]),
    Diagnostic(DiagData),
}

struct SysmicHmi {
    start_time: Instant,
    last_time: f64,
    // [Tiempo, Velocidad] para cada rueda
    vel_history: [Vec<[f64; 2]>; 4],
    current_vels: [f64; 4],
    last_angles: [u16; 4],
    
    // Conexión Serie
    available_ports: Vec<String>,
    selected_port: String,
    connected_port: Option<String>,
    rx_channel: Option<mpsc::Receiver<SerialMessage>>,
    tx_channel: Option<mpsc::Sender<u8>>,

    // Diagnóstico AS5600
    diag_data: Option<DiagData>,

    // Grabación CSV
    is_recording: bool,
    recorded_data: Vec<[f64; 5]>, // [tiempo, vel1, vel2, vel3, vel4]
}

impl Default for SysmicHmi {
    fn default() -> Self {
        let mut app = Self {
            start_time: Instant::now(),
            last_time: 0.0,
            vel_history: [vec![], vec![], vec![], vec![]],
            current_vels: [0.0; 4],
            last_angles: [0; 4],
            
            available_ports: vec![],
            selected_port: String::new(),
            connected_port: None,
            rx_channel: None,
            tx_channel: None,
            diag_data: None,
            is_recording: false,
            recorded_data: Vec::new(),
        };
        app.refresh_ports();
        app
    }
}

impl SysmicHmi {
    fn refresh_ports(&mut self) {
        self.available_ports.clear();
        if let Ok(ports) = serialport::available_ports() {
            for port in ports {
                self.available_ports.push(port.port_name);
            }
            if !self.available_ports.is_empty() && self.selected_port.is_empty() {
                self.selected_port = self.available_ports[0].clone();
            }
        }
    }

    fn connect_serial(&mut self) {
        if self.selected_port.is_empty() { return; }
        // Reiniciar cinemática para evitar spike de velocidad en el primer paquete
        self.last_angles = [0; 4];
        // Restar 1 s garantiza dt > 0.5 en el primer paquete → el spike guard
        // recalibra la referencia sin calcular velocidad, evitando picos en el gráfico.
        self.last_time = self.start_time.elapsed().as_secs_f64() - 1.0;
        self.current_vels = [0.0; 4];
        for h in &mut self.vel_history { h.clear(); }

        let port_name = self.selected_port.clone();
        let (data_tx, data_rx) = mpsc::channel::<SerialMessage>();
        let (cmd_tx, cmd_rx) = mpsc::channel::<u8>();
        self.rx_channel = Some(data_rx);
        self.tx_channel = Some(cmd_tx);
        self.connected_port = Some(port_name.clone());

        // Hilo independiente: lee telemetría del STM32 y escribe comandos al STM32
        thread::spawn(move || {
            let mut port = match serialport::new(&port_name, 115200)
                .timeout(Duration::from_millis(10))
                .open() {
                Ok(p) => p,
                Err(_) => return,
            };

            let mut buffer: Vec<u8> = Vec::new();
            let mut read_buf = [0u8; 1024];

            loop {
                // --- TX: enviar comandos pendientes al MCU ---
                while let Ok(byte) = cmd_rx.try_recv() {
                    if port.write_all(&[byte]).is_err() { return; }
                }

                // --- RX: leer bytes del puerto ---
                match port.read(&mut read_buf) {
                    Ok(t) if t > 0 => buffer.extend_from_slice(&read_buf[..t]),
                    Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => (),
                    Err(_) => break,
                    _ => (),
                }

                // --- Parser de tramas binarias ---
                'parse: loop {
                    if buffer.len() < 2 { break 'parse; }

                    if buffer[0] == 0xAA && buffer[1] == 0xBB {
                        // Trama telemetría: 12 bytes [AA BB ang×4(8B) CHK 0A]
                        if buffer.len() < 12 { break 'parse; }
                        if buffer[11] == 0x0A {
                            let payload = &buffer[2..10];
                            let chk: u8 = payload.iter().copied().fold(0u8, |acc, x| acc.wrapping_add(x));
                            if chk == buffer[10] {
                                let ang1 = u16::from_le_bytes([buffer[2], buffer[3]]);
                                let ang2 = u16::from_le_bytes([buffer[4], buffer[5]]);
                                let ang3 = u16::from_le_bytes([buffer[6], buffer[7]]);
                                let ang4 = u16::from_le_bytes([buffer[8], buffer[9]]);
                                if data_tx.send(SerialMessage::Telemetry([ang1, ang2, ang3, ang4])).is_err() {
                                    return;
                                }
                            }
                            buffer.drain(0..12);
                        } else {
                            buffer.remove(0);
                        }
                    } else if buffer[0] == 0xCC && buffer[1] == 0xDD {
                        // Trama diagnóstico: 48 bytes [CC DD sensor×4(44B) CHK 0A]
                        if buffer.len() < 48 { break 'parse; }
                        if buffer[47] == 0x0A {
                            let payload = &buffer[2..46];
                            let chk: u8 = payload.iter().copied().fold(0u8, |acc, x| acc.wrapping_add(x));
                            if chk == buffer[46] {
                                let mut diag = DiagData::default();
                                for i in 0..4 {
                                    let b = i * 11; // 11 bytes por sensor
                                    let s = &mut diag.sensors[i];
                                    s.i2c_ok    = payload[b] != 0;
                                    s.zpos      = u16::from_le_bytes([payload[b+1], payload[b+2]]);
                                    s.mpos      = u16::from_le_bytes([payload[b+3], payload[b+4]]);
                                    s.mang      = u16::from_le_bytes([payload[b+5], payload[b+6]]);
                                    s.status_reg = payload[b+7];
                                    s.agc       = payload[b+8];
                                    s.magnitude = u16::from_le_bytes([payload[b+9], payload[b+10]]);
                                }
                                if data_tx.send(SerialMessage::Diagnostic(diag)).is_err() {
                                    return;
                                }
                            }
                            buffer.drain(0..48);
                        } else {
                            buffer.remove(0);
                        }
                    } else {
                        buffer.remove(0);
                    }
                }
            }
        });
    }

    fn disconnect_serial(&mut self) {
        // Destruir ambos canales hace que el hilo serial falle en el siguiente
        // send/recv y se cierre de forma autónoma y ordenada.
        self.rx_channel = None;
        self.tx_channel = None;
        self.connected_port = None;
    }

    fn save_recording_csv(&mut self) {
        let timestamp = chrono::Local::now().format("%Y%m%d_%H%M%S").to_string();
        let filename = format!("recording_{}.csv", timestamp);
        if let Ok(mut file) = File::create(&filename) {
            let _ = writeln!(file, "tiempo_s,vel_rueda1_rad_s,vel_rueda2_rad_s,vel_rueda3_rad_s,vel_rueda4_rad_s");
            for row in &self.recorded_data {
                let _ = writeln!(file, "{:.4},{:.4},{:.4},{:.4},{:.4}", row[0], row[1], row[2], row[3], row[4]);
            }
        }
        self.recorded_data.clear();
    }
}

impl eframe::App for SysmicHmi {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let t = self.start_time.elapsed().as_secs_f64();

        // 1. LÓGICA DE DATOS (Real USB vs Simulación)
        if let Some(rx) = &self.rx_channel {
            // -- MODO USB: Procesar todas las tramas pendientes en el canal
            let mut new_telemetry = false;
            let mut latest_angles = [0u16; 4];

            while let Ok(msg) = rx.try_recv() {
                match msg {
                    SerialMessage::Telemetry(angles) => {
                        latest_angles = angles;
                        new_telemetry = true;
                    }
                    SerialMessage::Diagnostic(data) => {
                        self.diag_data = Some(data);
                    }
                }
            }

            if new_telemetry {
                let dt = t - self.last_time;
                // Guard: si dt > 0.5 s (primer paquete o laguna) se recalibra la
                // referencia sin calcular velocidad para evitar spikes visuales.
                if dt > 0.5 {
                    self.last_angles = latest_angles;
                    self.last_time = t;
                } else if dt > 0.001 {
                    for i in 0..4 {
                        let mut delta_ticks = latest_angles[i] as f64 - self.last_angles[i] as f64;

                        // Unwrap: compensar cruce 0↔4095 del encoder absoluto
                        if delta_ticks >  ENCODER_RESOLUTION / 2.0 { delta_ticks -= ENCODER_RESOLUTION; }
                        if delta_ticks < -ENCODER_RESOLUTION / 2.0 { delta_ticks += ENCODER_RESOLUTION; }

                        self.current_vels[i] = delta_ticks * (2.0 * PI / ENCODER_RESOLUTION) / dt;

                        self.vel_history[i].push([t, self.current_vels[i]]);
                        if self.vel_history[i].len() > MAX_DATA_POINTS {
                            self.vel_history[i].remove(0);
                        }
                    }
                    self.last_angles = latest_angles;
                    self.last_time = t;

                    if self.is_recording {
                        self.recorded_data.push([
                            t,
                            self.current_vels[0],
                            self.current_vels[1],
                            self.current_vels[2],
                            self.current_vels[3],
                        ]);
                    }
                }
            }
        }

        // Solicitar al sistema que redibuje constantemente (Bucle continuo)
        ctx.request_repaint();

        // 2. INTERFAZ GRÁFICA (Estilos)
        let mut style = (*ctx.style()).clone();
        style.visuals.window_fill = COLOR_BG;
        style.visuals.panel_fill = COLOR_BG;
        ctx.set_style(style);

        // --- CABECERA Y PANEL DE CONEXIÓN ---
        egui::TopBottomPanel::top("header").show(ctx, |ui| {
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                ui.heading(
                    egui::RichText::new("SYSMIC ROBOTICS - SSL RUST HMI")
                        .color(COLOR_SYSMIC_BLUE)
                        .size(24.0)
                        .strong(),
                );
                
                // Controles de Puerto COM alineados a la derecha
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if self.connected_port.is_none() {
                        if ui.button("Conectar USB").clicked() {
                            self.connect_serial();
                        }
                        if ui.button("↻").clicked() {
                            self.refresh_ports();
                        }
                        egui::ComboBox::from_id_source("com_ports")
                            .selected_text(&self.selected_port)
                            .show_ui(ui, |ui| {
                                for p in &self.available_ports {
                                    ui.selectable_value(&mut self.selected_port, p.clone(), p);
                                }
                            });
                        ui.label(
                            egui::RichText::new("⬛ Desconectado")
                                .color(Color32::from_rgb(160, 160, 160))
                                .strong(),
                        );
                    } else {
                        if ui.button("Desconectar").clicked() {
                            self.disconnect_serial();
                        }
                        let rec_btn_text = if self.is_recording { "⏹ Detener Grabación" } else { "⏺ Grabar CSV" };
                        let rec_btn_color = if self.is_recording { Color32::RED } else { Color32::from_rgb(0, 200, 0) };
                        let rec_btn = egui::Button::new(egui::RichText::new(rec_btn_text).color(rec_btn_color));
                        if ui.add(rec_btn).clicked() {
                            if self.is_recording {
                                self.is_recording = false;
                                self.save_recording_csv();
                            } else {
                                self.recorded_data.clear();
                                self.is_recording = true;
                            }
                        }
                        if ui.button("🔍 Diagnóstico AS5600").clicked() {
                            if let Some(tx) = &self.tx_channel {
                                let _ = tx.send(0xDD);
                            }
                        }
                        ui.label(
                            egui::RichText::new(format!("🟢 Leyendo STM32: {}", self.selected_port))
                                .color(Color32::from_rgb(0, 255, 0))
                                .strong(),
                        );
                    }
                });
            });
            ui.add_space(10.0);
        });

        // --- PANEL IZQUIERDO (Gráficos) ---
        // Ahora es redimensionable y por defecto un poco más ancho (450px)
        egui::SidePanel::left("plots_panel")
            .resizable(true)
            .default_width(450.0)
            .min_width(350.0)
            .show(ctx, |ui| {
                ui.add_space(10.0);
                for i in 0..4 {
                    ui.group(|ui| {
                        ui.label(
                            egui::RichText::new(format!("VELOCIDAD RUEDA {} (rad/s)", i + 1))
                                .color(COLOR_TEXT)
                                .strong(),
                        );
                        
                        let line = Line::new(PlotPoints::new(self.vel_history[i].clone()))
                            .color(CHART_COLORS[i])
                            .width(2.0);

                        Plot::new(format!("plot_{}", i))
                            .height(130.0)
                            .show_axes([false, true])
                            .include_y(30.0)
                            .include_y(-30.0)
                            .allow_drag(false)
                            .allow_zoom(false)
                            .show(ui, |plot_ui| plot_ui.line(line));
                    });
                    ui.add_space(10.0);
                }
            });

        // --- PANEL DERECHO (Diagnóstico AS5600) ---
        // Siempre visible — muestra los datos del último diagnóstico solicitado.
        egui::SidePanel::right("diag_panel")
            .resizable(true)
            .default_width(260.0)
            .min_width(200.0)
            .show(ctx, |ui| {
                ui.add_space(8.0);
                ui.label(
                    egui::RichText::new("DIAGNÓSTICO AS5600")
                        .color(COLOR_SYSMIC_BLUE)
                        .strong()
                        .size(15.0),
                );
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    if self.connected_port.is_none() {
                        ui.add_space(10.0);
                        ui.label(
                            egui::RichText::new("Sin conexión USB.\nConecta el STM32\npara solicitar diagnóstico.")
                                .color(Color32::from_rgb(140, 140, 140)),
                        );
                    } else if let Some(diag) = self.diag_data.clone() {
                        for i in 0..4 {
                            ui.add_space(6.0);
                            let s = &diag.sensors[i];
                            ui.label(
                                egui::RichText::new(format!("■ Motor {} / I2C{}", i + 1, i + 1))
                                    .color(CHART_COLORS[i])
                                    .strong(),
                            );
                            if !s.i2c_ok {
                                ui.label(
                                    egui::RichText::new("  ⛔ SIN RESPUESTA I2C")
                                        .color(Color32::RED),
                                );
                            } else {
                                let md = (s.status_reg >> 5) & 1;
                                let ml = (s.status_reg >> 4) & 1;
                                let mh = (s.status_reg >> 3) & 1;
                                let (mag_text, mag_color) = if md == 0 {
                                    ("  ⚠ SIN IMÁN", Color32::RED)
                                } else if ml != 0 {
                                    ("  ⬇ DÉBIL (AGC max)", Color32::YELLOW)
                                } else if mh != 0 {
                                    ("  ⬆ FUERTE (AGC min)", Color32::from_rgb(255, 140, 0))
                                } else {
                                    ("  ✅ IMÁN OK", Color32::GREEN)
                                };
                                ui.label(egui::RichText::new(mag_text).color(mag_color));
                                ui.label(egui::RichText::new(format!("  AGC:{}  Mag:{}", s.agc, s.magnitude)).color(COLOR_TEXT));
                                ui.label(egui::RichText::new(format!("  ZPOS:{}  MPOS:{}", s.zpos, s.mpos)).color(COLOR_TEXT));
                                ui.label(egui::RichText::new(format!("  MANG:{}", s.mang)).color(COLOR_TEXT));
                            }
                        }
                    } else {
                        ui.add_space(10.0);
                        ui.label(
                            egui::RichText::new("⏳ Sin datos aún.\n\nPresiona el botón\n'🔍 Diagnóstico AS5600'\ndel encabezado.")
                                .color(Color32::from_rgb(255, 176, 0)),
                        );
                    }
                });
            });

        // --- PANEL CENTRAL (Vista 2D de la Base) ---
        egui::CentralPanel::default().show(ctx, |ui| {
            let rect = ui.available_rect_before_wrap();
            let center = rect.center();
            
            // REDUCCIÓN DE ESCALA DEL ROBOT (antes 0.7, ahora 0.45) para mejor proporción
            let scale = (rect.width().min(rect.height()) / 2.0) * 0.45; 

            let painter = ui.painter();

            let to_screen = |x: f64, y: f64| -> Pos2 {
                center + Vec2::new((x * scale as f64) as f32, (-y * scale as f64) as f32)
            };

            // 1. Dibujar Chasis (Círculo con corte "D")
            let cut_y: f64 = -0.75;
            let start_angle = cut_y.asin();
            let end_angle = PI - start_angle;
            let mut robot_shape = vec![];
            
            let steps = 60;
            for i in 0..=steps {
                let a = start_angle + (end_angle - start_angle) * (i as f64 / steps as f64);
                robot_shape.push(to_screen(a.cos(), a.sin()));
            }
            
            painter.add(egui::Shape::convex_polygon(
                robot_shape,
                COLOR_PANEL,
                Stroke::new(3.0, Color32::from_gray(80)),
            ));

            // 2. Círculos de colores (Patrón superior)
            let draw_circle = |cx: f64, cy: f64, r: f64, color: Color32| {
                painter.circle(
                    to_screen(cx, cy),
                    (r * scale as f64) as f32,
                    color,
                    Stroke::new(2.0, Color32::BLACK),
                );
            };

            draw_circle(0.0, 0.0, 0.25, Color32::from_rgb(255, 215, 0)); // Centro
            draw_circle(-0.45, 0.45, 0.18, Color32::from_rgb(255, 0, 255)); // FL
            draw_circle(0.45, 0.45, 0.18, Color32::from_rgb(0, 255, 0)); // FR
            draw_circle(-0.45, -0.45, 0.18, COLOR_SYSMIC_BLUE); // BL
            draw_circle(0.45, -0.45, 0.18, Color32::from_rgb(255, 140, 0)); // BR

            // 3. Dibujar Ruedas y Vectores
            for i in 0..4 {
                let angle_rad = WHEEL_ANGLES_DEG[i] * PI / 180.0;
                let x = angle_rad.cos();
                let y = angle_rad.sin();
                
                let wheel_center = to_screen(x, y);
                
                // --- Rueda (Línea gruesa tangente) ---
                let tangent_dir = Vec2::new(
                    -(angle_rad.sin() as f32),
                    -(angle_rad.cos() as f32) // Invertido por el eje Y de pantalla
                );
                
                let wheel_length = scale as f32 * 0.4;
                let p1 = wheel_center + tangent_dir * (wheel_length / 2.0);
                let p2 = wheel_center - tangent_dir * (wheel_length / 2.0);
                
                painter.line_segment(
                    [p1, p2],
                    Stroke::new(12.0, Color32::from_rgb(17, 17, 17)), // Llanta oscura
                );
                painter.line_segment(
                    [p1, p2],
                    Stroke::new(4.0, COLOR_SYSMIC_BLUE), // Detalle central
                );

                // --- Vector de Velocidad ---
                let vel = self.current_vels[i];
                // Escala ajustada levemente para que los vectores largos no se salgan rápido
                let vec_scale = vel * 0.06; 
                
                let force_x = (angle_rad + PI/2.0).cos() * vec_scale;
                let force_y = (angle_rad + PI/2.0).sin() * vec_scale;
                
                let vector_end = to_screen(x + force_x, y + force_y);
                
                let color = if vel >= 0.0 {
                    Color32::from_rgb(0, 255, 0) // Verde
                } else {
                    Color32::from_rgb(255, 0, 255) // Magenta
                };

                // Línea seleccionada y ajustada con su punta
                painter.line_segment([wheel_center, vector_end], Stroke::new(4.0, color));
                painter.circle_filled(vector_end, 5.0, color); 
            }
        });

    }
}

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1200.0, 800.0])
            .with_title("Sysmic Robotics - SSL HMI"),
        ..Default::default()
    };
    
    eframe::run_native(
        "Sysmic HMI",
        options,
        Box::new(|_cc| Box::new(SysmicHmi::default())),
    )
}