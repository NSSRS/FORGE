"""APG35F tracking starts without the old gun's measured lag estimates."""

from dataclasses import dataclass, field

from controls.controller.tracking import TrackingSettings
from robot_description.tool_profiles import profile_document
from .context import current_tool_id


def _air_tracking_data():
    data = profile_document("apg35f_air").get("tracking", {})
    lead = tuple(data.get("initial_lead_time_s", ()))
    source = data.get("initial_estimate_source")
    if lead != (0.0,) * 6 or not isinstance(source, str) or not source.strip():
        raise ValueError("APG35F requires its documented unmeasured zero initial lag")
    return lead, source


@dataclass(frozen=True)
class AirCooledTrackingSettings(TrackingSettings):
    """Keep generic PID bounds; estimate this gun's lag during preparation."""

    lead_time_s: tuple = field(default_factory=lambda: _air_tracking_data()[0])

    def __post_init__(self):
        super().__post_init__()
        if tuple(self.lead_time_s) != _air_tracking_data()[0]:
            raise ValueError("APG35F cannot inherit another gun's initial lag estimates")

    def document(self):
        result = super().document()
        result["initial_estimate_source"] = _air_tracking_data()[1]
        result["welding_gun_id"] = "apg35f_air"
        return result


def tracking_settings(*, weld_a1_shaper_only=False):
    """Return the original tracking defaults unchanged for the water-cooled gun."""
    cls = AirCooledTrackingSettings if current_tool_id() == "apg35f_air" else TrackingSettings
    return cls(weld_a1_shaper_only=weld_a1_shaper_only)
