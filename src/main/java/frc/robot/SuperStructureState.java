// Copyright (c) 2025 FRC 9785
// https://github.com/tonytigr/reefscape
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

public class SuperStructureState {

  public static final double SOURCE_HEIGHT = 0.15;
  public static final double SOURCE_ANGLE = 50; // 51

  public static final double L1_HEIGHT = 0;
  public static final double L2_HEIGHT = 14;
  public static final double L3_HEIGHT = 33.5;
  public static final double L4_HEIGHT = 69.75; // 68.5

  public static final double L1_ANGLE = 48.5;
  public static final double L2_ANGLE = 65; // 72
  public static final double L3_ANGLE = 66; // 71
  public static final double L4_ANGLE = 86;

  public static final double PROCESSOR_HEIGHT = 5;
  public static final double LOW_ALGAE_HEIGHT = 25;
  public static final double MID_ALGAE_HEIGHT = 44;
  public static final double TOP_ALGAE_HEIGHT = 81.5;

  public static final double PROCESSOR_ANGLE = 220;
  public static final double LOW_ALGAE_ANGLE = 210;
  public static final double MID_ALGAE_ANGLE = 210;
  public static final double TOP_ALGAE_ANGLE = 95; // 100

  // angle to pass the safty zone
  public static SuperStructureState STATE_SAFTY = new SuperStructureState("Safety", 180, 80);
  public static SuperStructureState STATE_ENDGAME = new SuperStructureState("EndGame", 12, 60);
  public static SuperStructureState STATE_SOURCE =
      new SuperStructureState("Source", SOURCE_HEIGHT, SOURCE_ANGLE);

  public static SuperStructureState STATE_L1 =
      new SuperStructureState("Coral:L1", L1_HEIGHT, L1_ANGLE);
  public static SuperStructureState STATE_L2 =
      new SuperStructureState("Coral:L2", L2_HEIGHT, L2_ANGLE);
  public static SuperStructureState STATE_L3 =
      new SuperStructureState("Coral:L3", L3_HEIGHT, L3_ANGLE);
  public static SuperStructureState STATE_L4 =
      new SuperStructureState("Coral:L4", L4_HEIGHT, L4_ANGLE);

  public static SuperStructureState STATE_PROCESSOR =
      new SuperStructureState("Processor", PROCESSOR_HEIGHT, PROCESSOR_ANGLE);
  public static SuperStructureState STATE_ALGAE_LOW =
      new SuperStructureState("Algae:L2", LOW_ALGAE_HEIGHT, LOW_ALGAE_ANGLE);
  public static SuperStructureState STATE_ALGAE_MID =
      new SuperStructureState("Algae:L3", MID_ALGAE_HEIGHT, MID_ALGAE_ANGLE);
  public static SuperStructureState STATE_ALGAE_TOP =
      new SuperStructureState("Barge", TOP_ALGAE_HEIGHT, TOP_ALGAE_ANGLE);

  public double height;
  public double angle;
  public String name;

  public SuperStructureState(String name, double height, double angle) {
    this.name = name;
    this.height = height;
    this.angle = angle;
  }
}
