require "garnet-animation"
require "./asset"
require "./ik"
require "./rig_motion"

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
    property? strip_root_rotation : Bool = false
    property? keep_root_y : Bool = true
    getter two_bone_ik = [] of TwoBoneIKConstraint
    getter fabrik_ik = [] of FabrikIKConstraint
    getter aim_ik = [] of AimIKConstraint
    getter last_root_motion : RootMotionDelta = RootMotionDelta.new

    @clips_by_name : Hash(String, Clip)
    @rig : RigMotion?
    @rest_pose : Pose
    @cached_raw_pose : Pose? = nil
    @prev_base_state : String? = nil
    @prev_samples : Hash(String, Float64) = {} of String => Float64
    @prev_root_pos : M::Vec3? = nil
    @prev_root_rot : M::Quaternion? = nil

    def initialize(@asset : Asset, @graph : Animation::AnimationGraph, *,
                   @root_motion_node : Int32? = nil,
                   @motions = {} of String => Animation::PropertyClip, animation_set : String? = nil)
      @clips_by_name = {} of String => Clip
      durations = {} of String => Float64
      @asset.clips.each do |clip|
        if name = clip.name
          @clips_by_name[name] = clip
          durations[name] = clip.duration.total_seconds
        end
      end
      @rest_pose = @asset.pose
      @evaluator = Animation::GraphEvaluator.new(@graph, durations, clips: @motions, animation_set: animation_set)
      seed_root_motion
    end

    def set_float(name : String, value : Float64) : Nil
      @evaluator.set_float(name, value)
      @cached_raw_pose = nil
    end

    def set_bool(name : String, value : Bool) : Nil
      @evaluator.set_bool(name, value)
      @cached_raw_pose = nil
    end

    def set_int(name : String, value : Int32) : Nil
      @evaluator.set_int(name, value)
      @cached_raw_pose = nil
    end

    def fire_trigger(name : String) : Nil
      @evaluator.fire_trigger(name)
      @cached_raw_pose = nil
    end

    def current_state(layer : String) : String
      @evaluator.current_state(layer)
    end

    # Advances the graph by *delta*, returning `{fired_events, root_motion_delta}`.
    def advance(delta : Time::Span) : Tuple(Array(Animation::FiredEvent), RootMotionDelta)
      return {[] of Animation::FiredEvent, RootMotionDelta.new} if @paused
      events = @evaluator.advance(delta)
      evals = @evaluator.evaluate
      raw = evaluate_raw_pose(evals)
      @cached_raw_pose = raw
      @last_root_motion = compute_root_motion(evals, raw, delta)
      {events, @last_root_motion}
    end

    # Evaluates the blended, masked, root-motion-stripped, IK-solved pose.
    def pose : Pose
      current = @cached_raw_pose || (@cached_raw_pose = evaluate_raw_pose(@evaluator.evaluate))
      if (root_idx = @root_motion_node) && (@strip_root_translation || @strip_root_rotation)
        if @strip_root_translation
          current = current.strip_root_motion(root_idx, keep_y: @keep_root_y, strip_rotation: @strip_root_rotation)
        elsif @strip_root_rotation
          trs = current.local_transform(root_idx)
          if trs.is_a?(M::Transform3D)
            local = current.copy_local
            local[root_idx] = M::Transform3D.new(trs.position, M::Quaternion.identity, trs.scale)
            current = current.with_local(local)
          end
        end
      end
      apply_ik(current)
    end

    # Reuse the same layer sampler when an editor or ECS animator owns the clock.
    def evaluate_raw_pose(evals : Array(Animation::LayerEvaluation)) : Pose
      return @rest_pose if evals.empty?

      result = @rest_pose
      evals.each do |layer_eval|
        next if layer_eval.weight <= 0_f32
        layer_pose = sample_layer(layer_eval)
        mask = layer_eval.mask
        mask = nil if mask && !mask.weights.empty? && mask.weights.keys.all?(&.starts_with?("property:"))
        if layer_eval.additive
          resolved_mask = mask.try { |entry| @asset.bone_mask(entry.weights) }
          result = result.blend_additive(layer_pose, @rest_pose, layer_eval.weight, resolved_mask)
        elsif mask
          resolved_mask = @asset.bone_mask(mask.weights)
          result = result.blend(layer_pose, layer_eval.weight, resolved_mask)
        else
          result = layer_eval.weight == 1_f32 ? layer_pose : result.blend(layer_pose, layer_eval.weight)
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
        sampled = sampled_pose(sample.clip, sample.time, sample.looping)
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

    private def sampled_pose(name, time, looping = false)
      if (motion = @motions[name]?) && RigMotion.rigged?(motion)
        (@rig ||= RigMotion.new(@asset)).pose(motion, time)
      elsif clip = @clips_by_name[name]?
        @asset.pose(time.seconds, clip: clip, loop: looping)
      else
        @rest_pose
      end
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
      evals = @evaluator.evaluate
      raw = evaluate_raw_pose(evals)
      @cached_raw_pose = raw
      record_base_samples(evals)
      trs = raw.local_transform(root_idx)
      return unless trs.is_a?(M::Transform3D)
      @prev_root_pos = trs.position
      @prev_root_rot = trs.orientation
    end

    private def record_base_samples(evals : Array(Animation::LayerEvaluation)) : Nil
      @prev_samples.clear
      if base = evals.first?
        @prev_base_state = base.state
        base.to_samples.each { |sample| @prev_samples[sample.clip] = sample.time }
      else
        @prev_base_state = nil
      end
    end

    private def loop_wrapped?(base : Animation::LayerEvaluation?, delta : Time::Span) : Bool
      return false unless base && delta > Time::Span.zero && base.state == @prev_base_state
      base.to_samples.any? do |sample|
        prev_t = @prev_samples[sample.clip]?
        sample.looping && prev_t && sample.time < prev_t
      end
    end

    private def compute_root_motion(evals : Array(Animation::LayerEvaluation), raw : Pose, delta : Time::Span) : RootMotionDelta
      root_idx = @root_motion_node || return RootMotionDelta.new
      trs = raw.local_transform(root_idx)
      return RootMotionDelta.new unless trs.is_a?(M::Transform3D)
      prev_pos = @prev_root_pos
      prev_rot = @prev_root_rot
      @prev_root_pos = trs.position
      @prev_root_rot = trs.orientation

      base = evals.first?
      result = if loop_wrapped?(base, delta) && base
                 integrate_wrapped_root_motion(root_idx, base)
               elsif prev_pos && prev_rot
                 RootMotionDelta.new(trs.position - prev_pos, trs.orientation * prev_rot.conjugate)
               else
                 RootMotionDelta.new
               end
      record_base_samples(evals)
      result
    end

    # Integrates root translation & rotation across a looping clip wrap
    # (`[prev_time..duration] + [0..curr_time]`) so looping locomotion never
    # produces a negative teleport spike.
    private def integrate_wrapped_root_motion(root_idx : Int32, base : Animation::LayerEvaluation) : RootMotionDelta
      total_weight = 0_f32
      delta_pos = M::Vec3.new
      delta_rot = M::Quaternion.identity

      base.to_samples.each do |sample|
        delta = sample_root_motion_delta(root_idx, sample) || next
        sample_pos, sample_rot = delta
        delta_pos = delta_pos + sample_pos * sample.weight
        delta_rot = total_weight == 0_f32 ? sample_rot : delta_rot.slerp(sample_rot, sample.weight / (total_weight + sample.weight))
        total_weight += sample.weight
      end

      return RootMotionDelta.new if total_weight <= 0_f32
      RootMotionDelta.new(delta_pos * (1_f32 / total_weight), delta_rot)
    end

    private def sample_root_motion_delta(root_idx : Int32, sample : Animation::ClipSample) : Tuple(M::Vec3, M::Quaternion)?
      return if sample.weight <= 0_f32
      duration = @motions[sample.clip]?.try(&.duration) || @clips_by_name[sample.clip]?.try(&.duration.total_seconds) || return
      prev_t = @prev_samples[sample.clip]? || return
      return if duration <= 0.0

      prev_trs = sampled_pose(sample.clip, prev_t).local_transform(root_idx)
      curr_trs = sampled_pose(sample.clip, sample.time).local_transform(root_idx)
      return unless prev_trs.is_a?(M::Transform3D) && curr_trs.is_a?(M::Transform3D)

      if sample.looping && sample.time < prev_t
        start_trs = sampled_pose(sample.clip, 0.0).local_transform(root_idx)
        end_trs = sampled_pose(sample.clip, duration).local_transform(root_idx)
        return unless start_trs.is_a?(M::Transform3D) && end_trs.is_a?(M::Transform3D)
        pos = (end_trs.position - prev_trs.position) + (curr_trs.position - start_trs.position)
        rot = (end_trs.orientation * prev_trs.orientation.conjugate) *
              (curr_trs.orientation * start_trs.orientation.conjugate)
        {pos, rot}
      else
        {curr_trs.position - prev_trs.position, curr_trs.orientation * prev_trs.orientation.conjugate}
      end
    end
  end
end
