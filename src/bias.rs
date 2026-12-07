use gnss_rtk::prelude::{BiasRuntime, EnvironmentalBias, TroposphereModel};

/// [EnvironmentalBias] implementation, using the models built in the solver.
#[derive(Default)]
pub struct EnvironmentBias {
    /// [TroposphereModel] in use
    troposphere: TroposphereModel,
}

impl EnvironmentalBias for EnvironmentBias {
    fn troposphere_bias_m(&self, rtm: &BiasRuntime) -> f64 {
        self.troposphere.bias_m(rtm)
    }

    fn ionosphere_bias_m(&self, _: &BiasRuntime) -> f64 {
        // TODO: Klobuchar model, from GPS/QZSS LNAV subframe 4 page 18
        0.0
    }
}
