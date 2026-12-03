require "./asset"

module Garnet::Model
  # Inverse kinematics solvers operating directly on immutable `Garnet::Model::Pose`s.
  module IK
    alias M = Garnet::Math

    # Shortest-arc quaternion rotating unit/non-zero vector *from* onto *to*.
    def self.from_to_rotation(from : M::Vec3, to : M::Vec3) : M::Quaternion
      u = from.normalized? || return M::Quaternion.identity
      v = to.normalized? || return M::Quaternion.identity
      dot = u.dot(v).clamp(-1_f32, 1_f32)
      return M::Quaternion.identity if dot > 0.99999_f32
      if dot < -0.99999_f32
        ortho = u.x.abs < 0.9_f32 ? M::Vec3.new(1_f32, 0_f32, 0_f32) : M::Vec3.new(0_f32, 1_f32, 0_f32)
        axis = u.cross(ortho).normalized? || M::Vec3.new(0_f32, 1_f32, 0_f32)
        return M::Quaternion.axis_angle(axis, ::Math::PI.to_f32)
      end
      axis = u.cross(v)
      M::Quaternion.new(axis.x, axis.y, axis.z, 1_f32 + dot)
    end

    # Analytic two-bone IK solver (root -> mid -> effector) using the law of
    # cosines with an optional pole target vector to control the bend plane.
    def self.two_bone(pose : Pose, root : Int32, mid : Int32, effector : Int32, target : M::Vec3, *,
                      pole : M::Vec3? = nil, weight : Float32 = 1.0_f32) : Pose
      blend = weight.clamp(0_f32, 1_f32)
      return pose if blend <= 0_f32

      pos_a = pose.joint_position(root)
      pos_b = pose.joint_position(mid)
      pos_c = pose.joint_position(effector)
      len_ab = (pos_b - pos_a).length
      len_bc = (pos_c - pos_b).length
      return pose if len_ab < 1e-5_f32 || len_bc < 1e-5_f32

      to_target = target - pos_a
      dist = to_target.length
      return pose if dist < 1e-5_f32
      dir = to_target * (1_f32 / dist)

      max_reach = len_ab + len_bc - 1e-4_f32
      min_reach = (len_ab - len_bc).abs + 1e-4_f32
      clamped = dist.clamp(min_reach, max_reach)

      cos_a = ((len_ab * len_ab + clamped * clamped - len_bc * len_bc) / (2_f32 * len_ab * clamped)).clamp(-1_f32, 1_f32)
      sin_a = ::Math.sqrt({0.0, 1.0 - cos_a.to_f64 * cos_a.to_f64}.max).to_f32

      bend_hint = compute_bend_axis(pos_a, pos_b, pos_c, dir, pole)
      desired_mid = pos_a + dir * (len_ab * cos_a) + bend_hint * (len_ab * sin_a)
      desired_eff = pos_a + dir * clamped

      solved = rotate_joint_toward(pose, root, pos_b - pos_a, desired_mid - pos_a, blend)
      mid_after = solved.joint_position(mid)
      eff_after = solved.joint_position(effector)
      rotate_joint_toward(solved, mid, eff_after - mid_after, desired_eff - mid_after, blend)
    end

    # Iterative FABRIK (Forward And Backward Reaching Inverse Kinematics) solver
    # for chains of 2 or more consecutive joints (`chain[0]` is anchored root,
    # `chain[-1]` is the end effector).
    def self.fabrik(pose : Pose, chain : Array(Int32), target : M::Vec3, *,
                    iterations : Int32 = 12, tolerance : Float32 = 0.001_f32, weight : Float32 = 1.0_f32) : Pose
      blend = weight.clamp(0_f32, 1_f32)
      return pose if chain.size < 2 || blend <= 0_f32

      positions = chain.map { |node| pose.joint_position(node) }
      lengths = (0...(chain.size - 1)).map { |idx| (positions[idx + 1] - positions[idx]).length }
      return pose if lengths.any? { |len| len < 1e-5_f32 }

      origin = positions.first
      total_length = lengths.sum
      if (target - origin).length >= total_length
        dir = (target - origin).normalized? || return pose
        (0...(chain.size - 1)).each { |idx| positions[idx + 1] = positions[idx] + dir * lengths[idx] }
      else
        iterations.times do
          break if (positions.last - target).length <= tolerance
          # Forward pass: pull end effector to target.
          positions[-1] = target
          (chain.size - 2).downto(0) do |idx|
            dir = (positions[idx] - positions[idx + 1]).normalized? || M::Vec3.new(0_f32, 1_f32, 0_f32)
            positions[idx] = positions[idx + 1] + dir * lengths[idx]
          end
          # Backward pass: re-anchor root and pull forward.
          positions[0] = origin
          (0...(chain.size - 1)).each do |idx|
            dir = (positions[idx + 1] - positions[idx]).normalized? || M::Vec3.new(0_f32, 1_f32, 0_f32)
            positions[idx + 1] = positions[idx] + dir * lengths[idx]
          end
        end
      end

      current = pose
      (0...(chain.size - 1)).each do |idx|
        joint = chain[idx]
        child = chain[idx + 1]
        from_vec = current.joint_position(child) - current.joint_position(joint)
        to_vec = positions[idx + 1] - positions[idx]
        current = rotate_joint_toward(current, joint, from_vec, to_vec, blend)
      end
      current
    end

    # Aim / look-at IK rotating *node* so its local *forward* axis points toward
    # model-space *target*, blended by *weight*.
    def self.aim(pose : Pose, node : Int32, target : M::Vec3, *,
                 forward : M::Vec3 = M::Vec3.new(0_f32, 0_f32, 1_f32), weight : Float32 = 1.0_f32) : Pose
      blend = weight.clamp(0_f32, 1_f32)
      return pose if blend <= 0_f32
      origin = pose.joint_position(node)
      to_target = (target - origin).normalized? || return pose
      world_rot = M::Quaternion.from_matrix(pose.joint_matrix(node))
      current_forward = world_rot.rotate(forward).normalized? || return pose
      rotate_joint_toward(pose, node, current_forward, to_target, blend)
    end

    private def self.compute_bend_axis(pos_a : M::Vec3, pos_b : M::Vec3, pos_c : M::Vec3,
                                       dir : M::Vec3, pole : M::Vec3?) : M::Vec3
      hint_vec = if pole_pt = pole
                   pole_pt - pos_a
                 else
                   pos_b - pos_a
                 end
      projected = hint_vec - dir * hint_vec.dot(dir)
      if unit = projected.normalized?
        return unit
      end
      fallback = dir.y.abs < 0.9_f32 ? M::Vec3.new(0_f32, 1_f32, 0_f32) : M::Vec3.new(1_f32, 0_f32, 0_f32)
      (fallback - dir * fallback.dot(dir)).normalized? || M::Vec3.new(0_f32, 0_f32, 1_f32)
    end

    private def self.rotate_joint_toward(pose : Pose, node : Int32, from_world : M::Vec3,
                                         to_world : M::Vec3, blend : Float32) : Pose
      local_trs = pose.local_transform(node)
      return pose unless local_trs.is_a?(M::Transform3D)
      delta_world = from_to_rotation(from_world, to_world)
      world_rot = M::Quaternion.from_matrix(pose.joint_matrix(node))
      target_world_rot = delta_world * world_rot

      parent_world_rot = if parent = pose.node_parent(node)
                           M::Quaternion.from_matrix(pose.joint_matrix(parent))
                         else
                           M::Quaternion.identity
                         end
      target_local_rot = parent_world_rot.conjugate * target_world_rot
      blended_rot = local_trs.orientation.slerp(target_local_rot, blend)

      locals = pose.copy_local
      locals[node] = M::Transform3D.new(local_trs.position, blended_rot, local_trs.scale)
      pose.with_local(locals)
    end
  end
end
