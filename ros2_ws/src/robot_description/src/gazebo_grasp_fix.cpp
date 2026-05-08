#include <algorithm>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <sdf/sdf.hh>

namespace gazebo
{
class GazeboGraspFix : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model_->GetWorld();

    sdf::ElementPtr arm = sdf->GetElement("arm");
    arm_name_ = arm && arm->HasElement("arm_name")
      ? arm->Get<std::string>("arm_name")
      : model_->GetName();
    palm_link_name_ = arm && arm->HasElement("palm_link")
      ? arm->Get<std::string>("palm_link")
      : "panda_hand";
    palm_link_ = model_->GetLink(palm_link_name_);

    if (arm) {
      sdf::ElementPtr link = arm->GetElement("gripper_link");
      while (link) {
        gripper_link_names_.push_back(link->Get<std::string>());
        link = link->GetNextElement("gripper_link");
      }
    }

    if (sdf->HasElement("gripper_joint")) {
      sdf::ElementPtr joint = sdf->GetElement("gripper_joint");
      while (joint) {
        gripper_joint_names_.push_back(joint->Get<std::string>());
        joint = joint->GetNextElement("gripper_joint");
      }
    } else {
      gripper_joint_names_.push_back("panda_finger_joint1");
      gripper_joint_names_.push_back("panda_finger_joint2");
    }

    if (sdf->HasElement("update_rate")) {
      update_rate_ = std::max(1.0, sdf->Get<double>("update_rate"));
    }
    if (sdf->HasElement("grip_count_threshold")) {
      grip_count_threshold_ = std::max(1, sdf->Get<int>("grip_count_threshold"));
    }
    if (sdf->HasElement("max_grip_count")) {
      max_grip_count_ = std::max(grip_count_threshold_, sdf->Get<int>("max_grip_count"));
    }
    if (sdf->HasElement("release_tolerance")) {
      release_tolerance_ = std::max(0.0, sdf->Get<double>("release_tolerance"));
    }
    release_position_ = 0.034 + release_tolerance_;
    if (sdf->HasElement("disable_collisions_on_attach")) {
      disable_collisions_on_attach_ = sdf->Get<bool>("disable_collisions_on_attach");
    }

    for (const std::string & name : gripper_link_names_) {
      physics::LinkPtr link = model_->GetLink(name);
      if (link) {
        gripper_links_.push_back(link);
      } else {
        gzerr << "[gazebo_grasp_fix] Could not find gripper link [" << name << "]\n";
      }
    }

    for (const std::string & name : gripper_joint_names_) {
      physics::JointPtr joint = model_->GetJoint(name);
      if (joint) {
        gripper_joints_.push_back(joint);
      } else {
        gzerr << "[gazebo_grasp_fix] Could not find gripper joint [" << name << "]\n";
      }
    }

    if (!palm_link_) {
      gzerr << "[gazebo_grasp_fix] Could not find palm link [" << palm_link_name_ << "]\n";
    }

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&GazeboGraspFix::OnUpdate, this));
    gzmsg << "[gazebo_grasp_fix] Loaded for arm [" << arm_name_ << "] with "
          << gripper_links_.size() << " gripper links.\n";
  }

private:
  void OnUpdate()
  {
    if (!world_ || !palm_link_) {
      return;
    }

    const common::Time now = world_->SimTime();
    if (update_rate_ > 0.0 && (now - last_update_).Double() < 1.0 / update_rate_) {
      return;
    }
    last_update_ = now;

    const double finger_position = AverageFingerPosition();
    if (attached_model_) {
      if (finger_position >= release_position_) {
        Detach();
      }
      return;
    }

    if (finger_position > close_position_) {
      grip_count_ = 0;
      candidate_model_.reset();
      return;
    }

    physics::ModelPtr candidate = FindGraspCandidate();
    if (!candidate) {
      grip_count_ = std::max(0, grip_count_ - 1);
      candidate_model_.reset();
      return;
    }

    if (candidate == candidate_model_) {
      grip_count_ = std::min(max_grip_count_, grip_count_ + 1);
    } else {
      candidate_model_ = candidate;
      grip_count_ = 1;
    }

    if (grip_count_ >= grip_count_threshold_) {
      Attach(candidate);
    }
  }

  physics::ModelPtr FindGraspCandidate() const
  {
    physics::ModelPtr best_candidate;
    double best_score = std::numeric_limits<double>::max();
    physics::Model_V models = world_->Models();
    for (const physics::ModelPtr & candidate : models) {
      if (!candidate || candidate == model_ || candidate->IsStatic()) {
        continue;
      }
      if (candidate->GetName().find("cube_") != 0) {
        continue;
      }
      physics::LinkPtr link = candidate->GetLink("link");
      if (!link) {
        continue;
      }

      const ignition::math::Vector3d cube_pos = link->WorldPose().Pos();
      const double palm_distance = cube_pos.Distance(palm_link_->WorldPose().Pos());
      if (palm_distance > grasp_radius_) {
        continue;
      }

      double min_left = std::numeric_limits<double>::max();
      double min_right = std::numeric_limits<double>::max();
      for (const physics::LinkPtr & gripper_link : gripper_links_) {
        const double distance = cube_pos.Distance(gripper_link->WorldPose().Pos());
        const std::string name = gripper_link->GetName();
        if (name.find("left") != std::string::npos) {
          min_left = std::min(min_left, distance);
        } else if (name.find("right") != std::string::npos) {
          min_right = std::min(min_right, distance);
        }
      }

      double score = palm_distance;
      if (min_left < gripper_link_radius_ && min_right < gripper_link_radius_) {
        score *= 0.5;
      }
      if (score < best_score) {
        best_score = score;
        best_candidate = candidate;
      }
    }
    return best_candidate;
  }

  double AverageFingerPosition() const
  {
    if (gripper_joints_.empty()) {
      return 0.0;
    }

    double total = 0.0;
    int count = 0;
    for (const physics::JointPtr & joint : gripper_joints_) {
      if (!joint) {
        continue;
      }
      total += joint->Position(0);
      ++count;
    }

    return count == 0 ? 0.0 : total / static_cast<double>(count);
  }

  void Attach(const physics::ModelPtr & candidate)
  {
    if (!candidate || attached_model_) {
      return;
    }

    physics::LinkPtr link = candidate->GetLink("link");
    if (!link) {
      return;
    }

    fixed_joint_ = world_->Physics()->CreateJoint("fixed", model_);
    fixed_joint_->Load(palm_link_, link, ignition::math::Pose3d::Zero);
    fixed_joint_->Init();
    fixed_joint_->SetName(model_->GetName() + "_grasp_fix_" + candidate->GetName());

    attached_model_ = candidate;
    candidate_model_.reset();
    grip_count_ = 0;
    attached_model_->SetLinearVel(ignition::math::Vector3d::Zero);
    attached_model_->SetAngularVel(ignition::math::Vector3d::Zero);

    if (disable_collisions_on_attach_) {
      link->SetCollideMode("none");
    }

    gzmsg << "[gazebo_grasp_fix] Attached [" << candidate->GetName()
          << "] to [" << palm_link_name_ << "].\n";
  }

  void Detach()
  {
    if (!attached_model_) {
      return;
    }

    const std::string name = attached_model_->GetName();
    physics::LinkPtr link = attached_model_->GetLink("link");
    if (fixed_joint_) {
      fixed_joint_->Detach();
      fixed_joint_.reset();
    }
    if (link && disable_collisions_on_attach_) {
      link->SetCollideMode("all");
    }

    attached_model_.reset();
    grip_count_ = 0;
    gzmsg << "[gazebo_grasp_fix] Released [" << name << "].\n";
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr palm_link_;
  std::vector<physics::LinkPtr> gripper_links_;
  std::vector<physics::JointPtr> gripper_joints_;
  physics::ModelPtr candidate_model_;
  physics::ModelPtr attached_model_;
  physics::JointPtr fixed_joint_;
  event::ConnectionPtr update_connection_;
  common::Time last_update_;
  std::string arm_name_;
  std::string palm_link_name_;
  std::vector<std::string> gripper_link_names_;
  std::vector<std::string> gripper_joint_names_;
  double update_rate_ = 30.0;
  double release_tolerance_ = 0.006;
  double close_position_ = 0.033;
  double release_position_ = 0.034 + release_tolerance_;
  double grasp_radius_ = 0.28;
  double gripper_link_radius_ = 0.11;
  int grip_count_threshold_ = 3;
  int max_grip_count_ = 8;
  int grip_count_ = 0;
  bool disable_collisions_on_attach_ = false;
};

GZ_REGISTER_MODEL_PLUGIN(GazeboGraspFix)
}  // namespace gazebo
