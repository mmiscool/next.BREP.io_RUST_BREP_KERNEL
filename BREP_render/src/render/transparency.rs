//! Weighted blended transparency for model faces. The depth test uses the
//! opaque scene, but transparent fragments contribute in any draw order.
use super::*;

const COLOR_ACCUMULATION: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const WEIGHT_ACCUMULATION: wgpu::TextureFormat = wgpu::TextureFormat::R16Float;

pub(super) struct Transparency {
    accumulate: wgpu::RenderPipeline,
    composite: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    targets: Option<TransparencyTargets>,
}

struct TransparencyTargets {
    size: (u32, u32),
    color: wgpu::TextureView,
    weight: wgpu::TextureView,
    bind: wgpu::BindGroup,
}

impl Transparency {
    pub(super) fn new(
        device: &wgpu::Device,
        mesh_shader: &wgpu::ShaderModule,
        solid_layout: &wgpu::PipelineLayout,
        format: wgpu::TextureFormat,
    ) -> Option<Self> {
        // WebGL2 cannot sample multisampled textures. Keep its direct alpha
        // pass without requiring different device features or limits.
        if device.adapter_info().backend == wgpu::Backend::Gl {
            return None;
        }

        let additive = wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::One,
            dst_factor: wgpu::BlendFactor::One,
            operation: wgpu::BlendOperation::Add,
        };
        let accumulate_target = |format| {
            Some(wgpu::ColorTargetState {
                format,
                blend: Some(wgpu::BlendState {
                    color: additive,
                    // The alpha channel of the color texture tracks how much
                    // light gets through all layers: product(1 - opacity).
                    alpha: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::Zero,
                        dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                        operation: wgpu::BlendOperation::Add,
                    },
                }),
                write_mask: wgpu::ColorWrites::ALL,
            })
        };
        let multisample = wgpu::MultisampleState {
            count: SAMPLES,
            ..Default::default()
        };
        let depth = |compare, bias| {
            Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(false),
                depth_compare: Some(compare),
                stencil: Default::default(),
                bias,
            })
        };

        let accumulate = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("accumulate transparent faces"),
            layout: Some(solid_layout),
            vertex: wgpu::VertexState {
                module: mesh_shader,
                entry_point: Some("vs_mesh"),
                compilation_options: Default::default(),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<MeshVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3],
                }],
            },
            fragment: Some(wgpu::FragmentState {
                module: mesh_shader,
                entry_point: Some("fs_transparent"),
                compilation_options: Default::default(),
                targets: &[
                    accumulate_target(COLOR_ACCUMULATION),
                    accumulate_target(WEIGHT_ACCUMULATION),
                ],
            }),
            primitive: Default::default(),
            // Match the depth test and edge bias of the ordinary blended pass.
            depth_stencil: depth(
                wgpu::CompareFunction::Less,
                wgpu::DepthBiasState {
                    constant: 4,
                    slope_scale: 2.0,
                    clamp: 0.0,
                },
            ),
            multisample,
            multiview_mask: None,
            cache: None,
        });

        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("transparent face accumulations"),
            entries: &[0, 1].map(|binding| wgpu::BindGroupLayoutEntry {
                binding,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: false },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: true,
                },
                count: None,
            }),
        });
        let composite_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("transparent face composite"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let composite_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("transparent face composite"),
            source: wgpu::ShaderSource::Wgsl(include_str!("transparency.wgsl").into()),
        });
        let composite = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("transparent face composite"),
            layout: Some(&composite_layout),
            vertex: wgpu::VertexState {
                module: &composite_shader,
                entry_point: Some("vs_fullscreen"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &composite_shader,
                entry_point: Some("fs_composite"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: Default::default(),
            depth_stencil: depth(wgpu::CompareFunction::Always, Default::default()),
            multisample,
            multiview_mask: None,
            cache: None,
        });
        Some(Self {
            accumulate,
            composite,
            layout,
            targets: None,
        })
    }

    pub(super) fn ensure_targets(&mut self, device: &wgpu::Device, width: u32, height: u32) {
        if self
            .targets
            .as_ref()
            .is_some_and(|targets| targets.size == (width, height))
        {
            return;
        }
        let texture = |format, label| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d {
                        width,
                        height,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: SAMPLES,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                        | wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        let color = texture(COLOR_ACCUMULATION, "transparent color and transmittance");
        let weight = texture(WEIGHT_ACCUMULATION, "transparent weight");
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("transparent face accumulations"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&weight),
                },
            ],
        });
        self.targets = Some(TransparencyTargets {
            size: (width, height),
            color,
            weight,
            bind,
        });
    }

    pub(super) fn begin_accumulation<'encoder>(
        &self,
        encoder: &'encoder mut wgpu::CommandEncoder,
        depth: &wgpu::TextureView,
    ) -> wgpu::RenderPass<'encoder> {
        let targets = self.targets.as_ref().expect("transparency targets ensured");
        let attachment = |view, clear| {
            Some(wgpu::RenderPassColorAttachment {
                view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(clear),
                    store: wgpu::StoreOp::Store,
                },
            })
        };
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("transparent face accumulation"),
            color_attachments: &[
                attachment(&targets.color, wgpu::Color::BLACK),
                attachment(&targets.weight, wgpu::Color::TRANSPARENT),
            ],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_pipeline(&self.accumulate);
        pass
    }

    pub(super) fn composite(&self, pass: &mut wgpu::RenderPass<'_>) {
        let targets = self.targets.as_ref().expect("transparency targets ensured");
        pass.set_pipeline(&self.composite);
        pass.set_bind_group(0, &targets.bind, &[]);
        pass.draw(0..3, 0..1);
    }
}
