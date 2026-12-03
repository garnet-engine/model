require "garnet-animation"
require "./asset"
require "./ik"

module Garnet::Model
  # Extracted per-step root motion delta in model-local space.
  record RootMotionDelta, translation : M::Vec3 = M::Vec3.new, rotation : M::Quaternion = M::Quaternion.identity

  record TwoBoneIKConstraint, root : Int32, mid : Int32, effector : Int32, target : M::Vec3,
    pole : M::Vec3? = nil, weight : Float32 = 1.0_f32

  record FabrikIKConstraint, chain : Array(Int32), target : M::Vec3,
    iterations : Int32 = 12, tolerance : Float32 = 0.001_f32, weight : Float32 = 1.0_f32

  record AimIKConstraint, node : Int32, target : M::Vec3,
    forward : M::Vec3 = M::Vec3.new(0_f32, 0_f32, 1_f32), weight : Float32 = 1.0_f32

  # Drives a skeletal `Model::Asset` from an `Animation::AnimationGraph`,
  # supporting 1D/2D blend spaces, timed state crossfades, layered bone masks,
  # deterministic animation events, root motion extraction, and IK constraints.
  class GraphPlayer
    getter asset : Asset
    getter graph : Animation::AnimationGraph
    getter evaluator : Animation::GraphEvaluator
    property? paused : Bool = false
    property root_motion_node : Int32? = nil
    property? strip_root_translation : Bool = true
    property? keep_root_y : Bool = true
    getter two_bone_ik = [] of TwoBoneIKConstraint
    getter fabrik_ik = [] of FabrikIKConstraint
    getter aim_ik = [] of AimIKConstraint
    getter last_root_motion : RootMotionDelta = RootMotionDelta.new

    @clips_by_name : Hash(String, Clip)
    @prev_root_pos : M::Vec3? = nil
    @prev_root_rot : M::Quaternion? = nil

    def initialize(@asset : Asset, @graph : Animation::AnimationGraph, *,
                   @root_motion_node : Int32? = nil)
      @clips_by_name = {} of String => Clip
      durations = {} of String => Float64
      @asset.clips.each do |clip|
        if name = clip.name
          @clips_by_name[name] = clip
          durations[name] = clip.duration.total_seconds
        end
      end
      @evaluator = Animation::GraphEvaluator.new(@graph, durations)
      seed_root_motion
    end

    def set_float(name : String, value : Float64) : Nil
      @evaluator.set_float(name, value)
    end

    def set_bool(name : String, value : Bool) : Nil
      @evaluator.set_bool(name, value)
    end

    def set_int(name : String, value : Int32) : Nil
      @evaluator.set_int(name, value)
    end

    def fire_trigger(name : String) : Nil
      @evaluator.fire_trigger(name)
    end

    def current_state(layer : String) : String
      @evaluator.current_state(layer)
    end

    # Advances the graph by *delta*, returning `{fired_events, root_motion_delta}`.
    def advance(delta : Time::Span) : Tuple(Array(Animation::FiredEvent), RootMotionDelta)
      return {[] of Animation::FiredEvent, RootMotionDelta.new} if @paused
      events = @evaluator.advance(delta)
      @last_root_motion = compute_root_motion
      {events, @last_root_motion}
    end

    # Evaluates the blended, masked, root-motion-stripped, IK-solved pose.
    def pose : Pose
      current = evaluate_raw_pose
      if (root_idx = @root_motion_node) && @strip_root_translation
        current = current.strip_root_translation(root_idx, keep_y: @keep_root_y)
      end
      apply_ik(current)
    end

    private def evaluate_raw_pose : Pose
      evals = @evaluator.evaluate
      return @asset.pose if evals.empty?

      result = sample_layer(evals.first)
      evals[1..].each do |layer_eval|
        next if layer_eval.weight <= 0_f32
        layer_pose = sample_layer(layer_eval)
        if mask = layer_eval.mask
          resolved_mask = @asset.bone_mask(mask.weights)
          result = result.blend(layer_pose, layer_eval.weight, resolved_mask)
        else
          result = result.blend(layer_pose, layer_eval.weight)
        end
      end
      result
    end

    private def sample_layer(layer_eval : Animation::LayerEvaluation) : Pose
      target_pose = sample_clips(layer_eval.to_samples)
      if (from_samples = layer_eval.from_samples) && layer_eval.blend_alpha < 1.0_f32
        from_pose = sample_clips(from_samples)
        from_pose.blend(target_pose, layer_eval.blend_alpha)
      else
        target_pose
      end
    end

    private def sample_clips(samples : Array(Animation::ClipSample)) : Pose
      return @asset.pose if samples.empty?
      acc : Pose? = nil
      acc_weight = 0_f32
      samples.each do |sample|
        next if sample.weight <= 0_f32
        clip = @clips_by_name[sample.clip]?
        sampled = clip ? @asset.pose(sample.time.seconds, clip: clip, loop: sample.looping) : @asset.pose
        if prev = acc
          total = acc_weight + sample.weight
          acc = prev.blend(sampled, sample.weight / total)
          acc_weight = total
        else
          acc = sampled
          acc_weight = sample.weight
        end
      end
      acc || @asset.pose
    end

    private def apply_ik(pose : Pose) : Pose
      current = pose
      @two_bone_ik.each do |constraint|
        current = IK.two_bone(current, constraint.root, constraint.mid, constraint.effector,
          constraint.target, pole: constraint.pole, weight: constraint.weight)
      end
      @fabrik_ik.each do |constraint|
        current = IK.fabrik(current, constraint.chain, constraint.target,
          iterations: constraint.iterations, tolerance: constraint.tolerance, weight: constraint.weight)
      end
      @aim_ik.each do |constraint|
        current = IK.aim(current, constraint.node, constraint.target,
          forward: constraint.forward, weight: constraint.weight)
      end
      current
    end

    private def seed_root_motion : Nil
      root_idx = @root_motion_node || return
      trs = evaluate_raw_pose.local_transform(root_idx)
      return unless trs.is_a?(M::Transform3D)
      @prev_root_pos = trs.position
      @prev_root_rot = trs.orientation
    end

    private def compute_root_motion : RootMotionDelta
      root_idx = @root_motion_node || return RootMotionDelta.new
      trs = evaluate_raw_pose.local_transform(root_idx)
      return RootMotionDelta.new unless trs.is_a?(M::Transform3D)
      prev_pos = @prev_root_pos
      prev_rot = @prev_root_rot
      @prev_root_pos = trs.position
      @prev_root_rot = trs.orientation
      return RootMotionDelta.new unless prev_pos && prev_rot
      delta_pos = trs.position - prev_pos
      delta_rot = trs.orientation * prev_rot.conjugate
      RootMotionDelta.new(delta_pos, delta_rot)
    end
  end
end
