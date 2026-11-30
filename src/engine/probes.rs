use bevy::prelude::*;

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct ProbeChannel {
    pub id: usize,
    pub name: String,
    pub field_type: String, // e.g. "Ez", "Hy", "Ex"
    pub position: [f32; 3],
    pub samples: Vec<[f64; 2]>, // [time_seconds, amplitude] (calculated result dataset)
}

impl ProbeChannel {
    pub fn new(id: usize, name: impl Into<String>, field_type: impl Into<String>, position: [f32; 3]) -> Self {
        Self {
            id,
            name: name.into(),
            field_type: field_type.into(),
            position,
            samples: Vec::new(),
        }
    }
}

#[allow(dead_code)]
#[derive(Resource, Default)]
pub struct SimulationProbes {
    pub channels: Vec<ProbeChannel>,
    pub next_id: usize,
    pub is_calculated: bool,
    pub current_time_step: usize,
    pub total_time_steps: usize,
    pub dt: f64,
}

impl SimulationProbes {
    pub fn add_probe(&mut self, name: impl Into<String>, field_type: impl Into<String>, position: [f32; 3]) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        self.channels.push(ProbeChannel::new(id, name, field_type, position));
        id
    }

    pub fn get_channel(&self, id: usize) -> Option<&ProbeChannel> {
        self.channels.iter().find(|c| c.id == id)
    }

    #[allow(dead_code)]
    pub fn get_channel_mut(&mut self, id: usize) -> Option<&mut ProbeChannel> {
        self.channels.iter_mut().find(|c| c.id == id)
    }


    /// Computes / populates probe records for a simulation run
    pub fn compute_dummy_run(&mut self, total_steps: usize) {
        self.total_time_steps = total_steps;
        self.dt = 1.0e-15; // e.g. 1 fs time step
        self.is_calculated = true;

        for (idx, channel) in self.channels.iter_mut().enumerate() {
            channel.samples.clear();
            let freq = 2.0e14 * (1.0 + idx as f64 * 0.2); // optical frequency (THz / ~1550nm)
            let t0 = 30.0 * self.dt;
            let tau = 15.0 * self.dt;

            for step in 0..total_steps {
                let t = step as f64 * self.dt;
                // Gaussian pulse modulated wave
                let env = (-((t - t0) / tau).powi(2)).exp();
                let carrier = (2.0 * std::f64::consts::PI * freq * (t - t0)).sin();
                let val = env * carrier;
                channel.samples.push([t, val]);
            }
        }
    }
}
