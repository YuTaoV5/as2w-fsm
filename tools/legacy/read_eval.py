import json
import sys

d = json.load(open(sys.argv[1]))
print("wind", round(d["rotation"]["sim_winding"], 3),
      "q", d["limits"]["peak_q_limit_excess_rad"],
      "tail", d["tail_stand_pass"],
      "quat", round(d["relative"]["final_quat_error_rad"], 3),
      "z", round(d["landing"]["final_base_z"], 3),
      "z_err", round(d["relative"]["base_z_error_m"], 3),
      "up", round(d["landing"]["final_upright"], 3),
      "v", round(d["landing"]["final_speed"], 3),
      "ct", d["landing"]["minimum_wheel_contact_fraction"],
      "rel_stance", d["relative"]["stance_pass"],
      "f+tail", d["pass_functional_tail"])
