/**********************************************************************
 *                                                                    *
 *  This file is part of the GOLD software                            *
 *                                                                    *
 *            University of Parma, Italy   1996-2001                  *
 *                                                                    *
 *       http://www.ARGO.ce.unipr.it                                  *
 *                                                                    *
 **********************************************************************/

// idee:
// try undersampling the image of a half
// matching tra grafi in stereo ed anche al fine di calibrazione

// 5 clustering con ll_media e ll_compute_canny(max=200; min=25)
// poi apertura
// NB: puoi limare molto la procedura di apertura in termini temporali
// e puoi ottenere velocità maggiori sostituendo Canny con qualcosa d'altro

#include <stdio.h>
#include <stdlib.h>
#include <forms.h>
#include <unistd.h>
#include <math.h>
#include"graphs.h"
#include"val.h"
#include"ThreadSafeFlags.h"
#include"OGLWindows.h"
#include"ll.h"

#define GRAPH_BUTTON_WIDTH 60
#define GRAPH_BUTTON_HEIGHT 20
#define GRAPH_SLIDER_WIDTH (2*GRAPH_BUTTON_WIDTH+4)
#define GRAPH_SLIDER_HEIGHT 20
#define GRAPH_CHOICE_WIDTH 80
#define GRAPH_CHOICE_HEIGHT 30
#define GRAPH_FORM_WIDTH GRAPH_SLIDER_WIDTH
#define GRAPH_FORM_HEIGHT (3*GRAPH_BUTTON_HEIGHT+14*GRAPH_SLIDER_HEIGHT+GRAPH_CHOICE_HEIGHT+10)
#define EMPTY_BUTTON_ID 4
#define MORPH_BUTTON_ID 5
#define EDGE_BUTTON_ID 6 
#define MEAN_BUTTON_ID 7
#define CLEAR_BUTTON_ID 8
#define FILENAME_MAX_LENGTH 100
#define NEW_FRAME_CMD 88
#define EMPTY_CMD 89
#define MORPH_CMD 90
#define NO_CMD 91
#define EDGE_CMD 92

#define CMAP_EMPTY_AREA 0x01
#define CMAP_GRAPH_MAPPED 0x02
#define CMAP_AGENT_PATH 0x10

#define MAX_PATH_POINTS 1000

typedef struct block_t{ // top left to bottom right in original image coordinates
  int xtop, ytop, xbottom, ybottom; // in xgraphsidim, ygraphsidim (visualization) image coordinates
  int py_xtopleft, py_ytopleft, py_xbottomright, py_ybottomright; // in pyramid x, y image coordinates
  int block_id, pyramid_pixels;
  int pattern_matched;
  struct block_t * next;
} block;

typedef struct graph_t{
  int sparse; // if not all subpart of it are connected via arcs (0 == not sparse, 1 == sparse)
  int constant_node_allocation;
  int nodes_number, arcs_number;
  // OSS: when an arc exists, its weight wa[i][j] is not null and the existence means "this node is UNDER the other"
  int ** wa; // weight of arcs: ==0 means arc not present, otherwise arc is present and wa[i][j] is the weight of the arc from node i to node j (oss: matrix is NOT sym)
  int * wn; // weight of nodes
  struct graph_t * next;
  block ** represented_image_blocks; // array mapping node number to represented image block
} graph;

void * Calloc(size_t omitted_no_more, int some_int){return 0;}
void die(){};int main(){return 0;}
static block * block_list_l, * block_list_r;
static block * pblock, * pblock2;
static FL_FORM * graphs_form;
static unsigned char * storage_buffer_8bpp;
static unsigned char * original_bufferl_8bpp;
static unsigned char * original_bufferr_8bpp;
static unsigned char * working_bufferl_8bpp, * working_bufferr_8bpp;
static unsigned char * rgba_image_labelsl, * rgba_image_labelsr;
static unsigned char * rgba_image_blocksl, * rgba_image_blocksr;
static int xgraphsidim, ygraphsidim;
static int penalization_factor;
static float threshold_sym, jolly_threshold_sym, aeral_piling_threshold;
static long current_frame;
static FL_OBJECT * morfologia_choice;
static int structuring[21]={9,3,3,1,1,1,0,1,2,0,1,2,1,0,0,2,0,0,2,2,2};
static int colormap[256][3]; //[i][0,1,2 for r,g,b]
static int it_no_erosione, it_no_espansione, it_no_apertura, it_no_chiusura;
static unsigned char * assignedl, * assignedr; /* characterization maps */
static int last_block_id_assigned;
static unsigned char * pyramidl, * pyramidr;
static unsigned char * labelsl, * labelsr; // contains the ids, also called label's id, going from 0 to 255
static int py_xdim, py_ydim, pyramid_element_trigger_threshold;
static int py_factor;
static int largest_box_half_width, largest_jolly_half_width;
static int top_row, bottom_row, colormap_dimension;
static int assigned_ids_counterl[256];
static int assigned_ids_counterr[256];
static int assigned_idsl[256]; // = 0 (not assigned)   = 1 (assigned)
static int assigned_idsr[256]; // = 0 (not assigned)   = 1 (assigned)
static int assigned_block_idsl[256]; // = 0 not assigned  = 1 assigned
static int assigned_block_idsr[256]; // = 0 not assigned  = 1 assigned
static char id_counter[256]; // for counting ids in rectangular areas
static int min_cluster_elements;
// sizes of bounding boxes in the form (xsize_low, ysize_low, #pixels)..(xsize_bigger, ysize_bigger, #pixels)..
static int box_sizes[9] = {4, 8, 0, 6, 12, 0, 8, 16, 0}; // may use small jollies 2x6
static int box_sizes_number = 3; // number of sizes in box_sizes array
static int jolly_sizes[3] = {2, 6, 0};
static int jolly_sizes_number = 1;
// graph matching global variables
static graph * pattern_graph_1, * pattern_graph_2, * pattern_graph_3;
static graph * limage_graph, * rimage_graph;
static int association[256]; // maps from [pattern graph index node] to image graph index node (== -1 if not associated)
static unsigned char associated[256];  // ==0 if graph image index node not already associated with a node of the pattern, ==1 otherwise
static unsigned char starting_index[256];

/*static int structuring[53]={25,5,5, 2,2, 
 0,0, 1,0, 2,0, 3,0, 4,0,
 0,1, 1,1, 2,1, 3,1, 4,1,
 0,2, 1,2,      3,2, 4,2,
 0,3, 1,3, 2,3, 3,3, 4,3,
 0,4, 1,4, 2,4, 3,4, 4,4
 }; */

void graphs_button_pressed(FL_OBJECT * fl_obj, long data);
void process_graphs_event(XEvent * observed);
void exec_graphs_elaboration(void);
void graphs_slider_moved(FL_OBJECT * fl_obj, long data);
void agent_path(int, int);
void assign_labels(unsigned char * buffer_8bpp, int * assigned_ids_counter, int * assigned_ids, unsigned char * labels, unsigned char * pyramid);
void collapse_ids(char a, char b, unsigned char * labels);

void collapse_block_ids_and_set_to_pattern_matched(block * bp1, block * bp2, unsigned char * assigned, int * assigned_block_ids){
  int x_py, y_py, offset, block_id_to_assign;
  if(bp1->block_id == bp2->block_id) die(" %s block ids already collapsed", __FILE__);
  bp1->pattern_matched = bp2->pattern_matched = 1;
  block_id_to_assign = bp1->block_id;
  assigned_block_ids[ bp2->block_id ] = 0;
  bp2->block_id = block_id_to_assign;
  for(x_py = bp2->py_xtopleft; x_py < bp2->py_xbottomright; x_py++) for(y_py = bp2->py_ytopleft ; y_py < bp2->py_ybottomright; y_py++){
    if((x_py>=0)&&(x_py<=py_xdim-2)&&(y_py>=0)&&(y_py<=py_ydim-2)){ offset = x_py + y_py * py_xdim; assigned[ offset ] = block_id_to_assign; }
  }
  return;
} // end collapse_block_ids

int associate_index(int to_ass_idx, int image_nodes){
  int i;
  if((to_ass_idx<0)||(to_ass_idx>255)) die(" %s - to associate index out of range (%d)", __FILE__, to_ass_idx);
  i = association[ to_ass_idx ];
  if( i != -1 ){ 
    associated[ i ] = 0; association[ to_ass_idx ] = -1; i++; i = i % image_nodes; 
    while( (associated[ i ]) && ( i != starting_index[ to_ass_idx ] ) ){ i++; i = i % image_nodes; }
    if( i != starting_index[ to_ass_idx ] ){ associated[ i ] = 1; association[ to_ass_idx ] = i; return to_ass_idx; } // else use again the starting index
  }else{ 
    starting_index[ to_ass_idx ] = i = 0; 
    while( associated[ i ] ){ i++; i = i % image_nodes; }
    associated[ i ] = 1; association[ to_ass_idx ] = i; 
    return to_ass_idx;
  }
  // here the starting index is used again
  if( to_ass_idx > 0 ) { 
    if(associate_index( to_ass_idx - 1, image_nodes ) == -1) return -1;
    i = 0; while( associated [ i ] ){ i++; i = i % image_nodes; }
    starting_index[ to_ass_idx ] = i; association[ to_ass_idx ] = i; associated[ i ] = 1;
    return to_ass_idx; 
  } else return -1;
} // end associate_index

// build the image graph from the block_list using only the not matched blocks
int build_image_graph(graph * image_graph, block * block_list){
  block * bp, * bp2;
  int image_nodes, i, j, start, end, hor_overlapping, ydiff;
  if(!image_graph) die(" %s - image graph not allocated: terrible!", __FILE__);
  bp = block_list; 
  image_nodes = 0;
  while(bp){
    if( ! (bp->pattern_matched) ) {
      image_graph->wn[image_nodes] = bp->pyramid_pixels; 
      image_graph->represented_image_blocks[image_nodes] = bp; 
      image_nodes++; 
    }
    bp = bp->next; 
  } 
  image_graph->nodes_number = image_nodes; // image nodes are blocks
  if(!image_nodes) return 0;
  for(i=0; i<image_nodes; i++) for(j=0; j<image_nodes; j++) image_graph->wa[i][j] = 0; // initialize without arcs (arc[i][j] means node i is under node j)
  bp = block_list; i = 0;
  while(bp){
    while((bp)&&(bp->pattern_matched)) bp = bp->next;
    if(!bp) continue;
    bp2 = block_list; j = 0;
    while(bp2){
      while((bp2)&&(bp2->pattern_matched)) bp2 = bp2->next;
      if(!bp2) continue;
      if(i!=j){ // weight of arcs from node i to node j measured in difference from the top of inode to the bottom of jnode, increase to infty if not hor overlapping
	ydiff = bp->ytop - bp2->ybottom;
	if(ydiff > 2 * py_factor) ydiff = 0; // if nodes (representing blocks) are vertically distant over 2 times the py_factor, they cannot be joined
	if(ydiff>=0){ // and then arc is present (distance not equal to infty if there is hor overlapping)
	   start = (bp->xtop<=bp2->xtop?bp2->xtop:bp->xtop);  
	   end = (bp->xbottom>=bp2->xbottom?bp2->xbottom:bp->xbottom);  
	   hor_overlapping = end-start;
	   if(hor_overlapping > 0) image_graph->wa[i][j] = ydiff;
	}
      }
      bp2 = bp2->next;
      j++;
    } // end while(bp2)
    bp = bp->next;
    i++;
  } // end while(bp)
  return 1; // success in building graph
} // end build_image_graph

void graph_match_exhaustive(graph * image_graph, graph * p_graphs, int * assigned_block_ids, unsigned char * assigned, block * block_list){
  graph * g;
  int i, j, to_associate_index, associated_index, graph_arc_present, image_arc_present, pattern_matches, weight_image_node_j, weight_image_node_i, weight_pattern_node_j, weight_pattern_node_i;

 MATCH_GRAPH_AGAIN:
  if(!build_image_graph(image_graph, block_list)) return;

  // match with i-pattern graph
  g = p_graphs;
  while(g){ // comparison with i-pattern represented by p
    if(g->nodes_number > image_graph->nodes_number){ g = g->next; continue; } // cannot do graph matching because the image graph contains less nodes than the pattern
    // generate all possible two graphs' subassociations
    for(i=0; i < g->nodes_number; i++){ association[ i ] = i; associated[ i ] = 1; starting_index[ i ] = i; }
    associated_index = to_associate_index = g->nodes_number - 1;
    do{
      if(associated_index == g->nodes_number - 1){ // one association completed, now just match the pattern
	// for(i=0; i<g->nodes_number; i++)printf("[%d]->%d ", i, association[i]); printf("\n");
	pattern_matches = 1;
	// check for every arc existence because matrix is NOT sym (coefficients are only ==1 for pattern graphs while they are positive integrals for image graph)
	for(i=0; ( i < g->nodes_number ) && pattern_matches; i++) for(j=0; ( j < g->nodes_number ) && pattern_matches; j++){
	  if(g->wa[i][j] != 0) graph_arc_present = 1; else graph_arc_present = 0;
	  if(image_graph->wa[association[i]][association[j]] != 0) image_arc_present = 1; else image_arc_present = 0;
	  if( ((image_arc_present)&&(!graph_arc_present)) || ((!image_arc_present)&&(graph_arc_present)) ) pattern_matches = 0;
	}
	/*  // NO!!!
	// now check that image graph's nodes not associated to pattern nodes are not connected with arcs to nodes associated to pattern's nodes (they are isolated)
	for(i=0; (i < image_graph->nodes_number) && pattern_matches; i++)
	  if( ! associated[ i ] ){
	    for(j=0; (j < image_graph->nodes_number) && pattern_matches; j++)
	      if( (image_graph->wa[i][j] != 0) && (associated[j]) ){ printf("not valid association from image graph %d->%d\n", i, j); pattern_matches = 0;}
	    if(pattern_matches) for(j=0; (j < image_graph->nodes_number) && pattern_matches; j++)
	      if( (image_graph->wa[j][i] != 0) && (associated[j]) ){ printf("not valid association from image graph %d->%d\n", j, i); pattern_matches = 0;}
	  }
	*/
	// check for the relative weight of graphs nodes connected by an arc
	for(i=0; ( i < g->nodes_number ) && pattern_matches; i++) for(j=i+1; ( j < g->nodes_number ) && pattern_matches; j++){
	  if(g->wa[i][j] != 0){ // arc is present
	    weight_pattern_node_i = g->wn[ i ]; weight_pattern_node_j = g->wn[ j ];
	    weight_image_node_i = image_graph->wn[ association[ i ] ]; weight_image_node_j = image_graph->wn[ association[ j ] ];
	    if( (weight_pattern_node_i != -1) && ( weight_pattern_node_j != -1) ){ // weight == -1 means just any weight, so no comparison has meaning 
	      if( ( (weight_image_node_i == weight_image_node_j) && (weight_pattern_node_i != weight_pattern_node_j) ) ||
		  ( (weight_image_node_i < weight_image_node_j) && (weight_pattern_node_i >= weight_pattern_node_j) )  ||
		  ( (weight_image_node_i > weight_image_node_j) && (weight_pattern_node_i <= weight_pattern_node_j) ) )
		pattern_matches = 0;
	    }
	  }
	}
	// if the match of graphs has been found, just assign correctly the assigned vector in order to collapse their block nodes id#
	if(pattern_matches){
	  for(i=0; i < image_graph->nodes_number; i++) associated[i] = 0; // BEWARE of THIS!!!
	  image_graph->represented_image_blocks[association[0]]->pattern_matched = 1;
	  for(i=0; i < g->nodes_number - 1; i++)
	    collapse_block_ids_and_set_to_pattern_matched(image_graph->represented_image_blocks[association[i]], image_graph->represented_image_blocks[association[i+1]], assigned, assigned_block_ids);
	  goto MATCH_GRAPH_AGAIN;
	} // end if pattern_matches
	// end of the test for that pattern match
      } // end if association index is such that a comparison should take place
    }while( (associated_index = associate_index(to_associate_index, image_graph->nodes_number)) != -1 /* end condition */ );  // end while associate_index
    g = g->next;
  } // end match with i-pattern graph
  return;
} // end graph_match_exhaustive

void initialize_pattern_graphs(void){
  pattern_graph_1 = Calloc(sizeof(graph), 1); pattern_graph_2 = Calloc(sizeof(graph), 1); pattern_graph_3 = Calloc(sizeof(graph), 1);
  pattern_graph_1->sparse = pattern_graph_2->sparse = pattern_graph_3->sparse = 0;
  pattern_graph_1->represented_image_blocks = pattern_graph_2->represented_image_blocks = pattern_graph_3->represented_image_blocks = NULL;
  pattern_graph_1->constant_node_allocation = pattern_graph_2->constant_node_allocation = pattern_graph_3->constant_node_allocation = 0;
  // pattern graph one: a single node of an isolated block
  pattern_graph_1->nodes_number = 1; pattern_graph_1->arcs_number = 0;
  pattern_graph_1->wn = Calloc(sizeof(int), 1); pattern_graph_1->wn[0] = -1; // this means: just match any node of any weight
  pattern_graph_1->wa = Calloc(sizeof(int *), 1);
  pattern_graph_1->wa[0] = Calloc(sizeof(int), 1); pattern_graph_1->wa[0][0] = 0; // arc from the same node to itself (autoring) not present
  // pattern graph two: two nodes (every node [index 0], under <image coordinates> big node [index 1])
  pattern_graph_2->nodes_number = 2; pattern_graph_2->arcs_number = 1;
  pattern_graph_2->wn = Calloc(sizeof(int), 2); pattern_graph_2->wn[0] = -1; pattern_graph_2->wn[1] = 1.0; // matches are relative to weight relationship between adjacent nodes if different from -1   ;;; in this case small under big should be   wn[0]=0.5 wn[1]=1.0
  pattern_graph_2->wa = Calloc(sizeof(int *), 2); 
  pattern_graph_2->wa[0] = Calloc(sizeof(int), 2); pattern_graph_2->wa[1] = Calloc(sizeof(int), 2);
  pattern_graph_2->wa[0][0] = pattern_graph_2->wa[1][1] = 0; // no autoring
  pattern_graph_2->wa[0][1] = 1; // small node is under big node
  pattern_graph_2->wa[1][0] = 0; // big node is not under small node::: mean: match any regular (just not to far) distance along the y image axis
  // pattern graph three: three nodes (small node [index 0], under <image coordinates> (any size) node [index 1], under small node [index 2])
  pattern_graph_3->nodes_number = 3; pattern_graph_3->arcs_number = 2;
  // in this case 0.6 and 1.0 and 0.4 would match small under big which is under small
  pattern_graph_3->wn = Calloc(sizeof(int), 3); pattern_graph_3->wn[0] = 0.6; pattern_graph_3->wn[1] = -1 /*1.0*/; pattern_graph_3->wn[2] = 0.4;
  pattern_graph_3->wa = Calloc(sizeof(int *), 3);
  pattern_graph_3->wa[0] = Calloc(sizeof(int), 3); pattern_graph_3->wa[1] = Calloc(sizeof(int), 3); pattern_graph_3->wa[2] = Calloc(sizeof(int), 3);
  pattern_graph_3->wa[0][0] = pattern_graph_3->wa[1][1] = pattern_graph_3->wa[2][2] = 0; // no autorings
  pattern_graph_3->wa[0][1] = 1; // small node is under big node and match any regular distance
  pattern_graph_3->wa[1][0] = 0;
  pattern_graph_3->wa[1][2] = 1; // big node is under the second small node
  pattern_graph_3->wa[2][1] = 0;
  pattern_graph_3->wa[0][2] = pattern_graph_3->wa[2][0] = 0; // not existent arc: in the match no arc should exist
  // join them in a list
  pattern_graph_3->next = pattern_graph_2;
  pattern_graph_2->next = pattern_graph_1;
  pattern_graph_1->next = NULL;
  return;
} // end initialize_pattern_graphs

void initialize_image_graph(graph ** g){ // here nodes_number is set to zero, but wa and wn allocations are realized just if there were 256 nodes (MAXNODES)
  int i, j;
  (*g) = Calloc(sizeof(graph), 1);
  (*g)->sparse = 1; (*g)->next = NULL; (*g)->constant_node_allocation = 256;
  (*g)-> nodes_number = 256; (*g)->arcs_number = 0;
  (*g)->wn = Calloc(sizeof(int), 256); for(i=0; i<256; i++) (*g)->wn[i]= 0; // all nodes are reset to weight==0
  (*g)->represented_image_blocks = Calloc(sizeof(block *), 256); for(i=0; i<256; i++) (*g)->represented_image_blocks[i] = NULL;
  (*g)->wa = Calloc(sizeof(int *), 256);
  for(i=0; i<256; i++) (*g)->wa[i] = Calloc(sizeof(int), 256);
  for(i=0; i<256; i++) for(j=0; j<256; j++) (*g)->wa[i][j] = 0; // no arcs
  return;
}

void clear_graph(graph * g){
  int i;
  if(!g) return;
  Free(g->wn);
  for(i=0; i<(!(g->constant_node_allocation)?g->nodes_number:g->constant_node_allocation); i++) Free(g->wa[i]);
  Free(g->wa);
  Free(g->represented_image_blocks); // array of pointer to block_t structure
  Free(g);
  return;
} // end clear_graph

void deallocate_pattern_graphs(void){ clear_graph(pattern_graph_1); clear_graph(pattern_graph_2); clear_graph(pattern_graph_3); }

void clear_isolated_in_buffer_on_square_basis_depending_on_count(unsigned char * wb, unsigned char * pyramid, int xsize, int ysize, int mincount){
  int i, x_pd, y_pd, off, x_im, y_im, im_off, top_row_mal_xsize;
  memset(pyramid, 0, py_xdim * py_ydim); 
  /* count "on" pixels for each pyramid element */
  top_row_mal_xsize = top_row * xsize; // displacement from the beginning of the working buffer "wb"
  for (i = top_row_mal_xsize; i < (bottom_row-top_row) * xsize + top_row_mal_xsize; i++ ){ // for each output image pixel (having 255=0xFF for set pixels)
    if( wb[ i ] == 255 ){
      y_pd = (i - top_row_mal_xsize) / xsize ; y_pd /= py_factor;
      x_pd = i % xsize ; x_pd /= py_factor;
      off = y_pd * py_xdim + x_pd;
      if( pyramid[ off ] < 255 ) pyramid[ off ] ++;
    }
  } // end for each output image pixel
  
    /* pyramid's elements are "on" only if they contain at least pyramid_element_trigger_threshold "on" image_to_draw pixels (having value 255) */
  for(y_pd = 0; y_pd < py_ydim-1; y_pd++)
    for(x_pd = 0; x_pd < py_xdim-1; x_pd++){
      off = y_pd * py_xdim + x_pd;
      if( ( pyramid[off] > mincount ) && ( x_pd > 0 /* noise */ ) ) pyramid[off] = 255;
      else{
	pyramid[off] = 0; // and blank also image_to_draw
	for(y_im = y_pd * py_factor; y_im < (y_pd+1) * py_factor; y_im ++)
	  for(x_im = x_pd * py_factor; x_im < (x_pd+1) * py_factor; x_im++){
	    im_off = y_im * xsize + x_im   +   top_row_mal_xsize;
	    wb[ im_off ] = 0;
	  }
      }
    }
  return;
} // end clear_isolated_...

void color_rgba_interest_buffer(unsigned char * rgba_blocks_buff, unsigned char * rgba_labels_buff, int * assigned_ids, int * assigned_block_ids, unsigned char * labels, unsigned char * assigned){
  int x_pd, y_pd, x_im, y_im, off, im_off, colormap_min_width;
  // draw set elements of pyramid
  memset( rgba_labels_buff, 0x00, xgraphsidim * (bottom_row - top_row) * 4 );
  memset( rgba_blocks_buff, 0x00, xgraphsidim * (bottom_row - top_row) * 4 );
  for(y_pd = 0; y_pd < py_ydim - 1; y_pd++)
    for(x_pd = 0; x_pd < py_xdim - 1; x_pd++){
      off = y_pd * py_xdim + x_pd;
      // draw assigned ids with the color indicated in the colormap
      if(labels[off]){ // labels #0 is not assigned as a convention
	if(labels[off] > colormap_dimension - 1){
	  colormap_min_width = 0; // it should be possible recompress used labels, since some are skimmed out because of count
	  for(im_off=1; im_off < 256; im_off++) if(assigned_ids[im_off]) colormap_min_width = im_off;
	  die(" %s - colormap not extended enough: please specify more colors (at least %d) [ last id = %d ]!", __FILE__, labels[off], colormap_min_width);
	}
	for(y_im = y_pd * py_factor; y_im < (y_pd+1) * py_factor; y_im ++)
	  for(x_im = x_pd * py_factor; x_im < (x_pd+1) * py_factor; x_im++){
	    im_off = (y_im * xgraphsidim + x_im) * 4;
	    rgba_labels_buff[ im_off ] = colormap[labels[off]][0]; // ids assigned increase sequentially (see function assign_label)
	    rgba_labels_buff[ im_off + 1 ] = colormap[labels[off]][1];
	    rgba_labels_buff[ im_off + 2 ] = colormap[labels[off]][2]; 
	    rgba_labels_buff[ im_off + 3 ] = 128;
	  }
      } // end if labels[off]
      if(assigned[off]){ // assigned values == #0 are not assigned to blocks as a convention
	if(assigned[off] > colormap_dimension - 1){
	  colormap_min_width = 0; // please recompress block used labels, since some are skimmed out because of join
	  for(im_off=1; im_off < 256; im_off++) if(assigned_block_ids[im_off]) colormap_min_width = im_off;
	  die(" %s - colormap not extended enough: please specify more colors (at least %d) [last block id = %d ]!", __FILE__, assigned[off], colormap_min_width);
	}
	for(y_im = y_pd * py_factor; y_im < (y_pd+1) * py_factor; y_im ++)
	  for(x_im = x_pd * py_factor; x_im < (x_pd+1) * py_factor; x_im++){
	    im_off = (y_im * xgraphsidim + x_im) * 4;
	    rgba_blocks_buff[ im_off     ] = colormap[assigned[off]][0]; // block ids assigned increase sequentially
	    rgba_blocks_buff[ im_off + 1 ] = colormap[assigned[off]][1];
	    rgba_blocks_buff[ im_off + 2 ] = colormap[assigned[off]][2];
	    rgba_blocks_buff[ im_off + 3 ] = 128;  
	  }
      } // end if assigned[off]
    }
  if( 
     (((py_ydim-2) * py_factor)*xgraphsidim + (py_xdim-2+1)*py_factor )*4 // last byte writeen in color_rgba_interest_buffer
     >
     xgraphsidim * (bottom_row - top_row) * 4
     )
    die(" %s - in color_rgba_interest_buffer written bytes for more than the allocation", __FILE__);

  return;
} // end color_rgba_interest_buffer

void draw_output(void){
  /* empty GL commands list */
  //GLClearWindow(&graphs_window);
  /* visualization of results */
  //GLDrawSubImage(&graphs_window, 0, 0, original_bufferl_8bpp, xgraphsidim, ygraphsidim, IMG_GREY);
  //GLDrawSubImage(&graphs_window, xgraphsidim, 0, original_bufferr_8bpp, xgraphsidim, ygraphsidim, IMG_GREY);
  //GLDrawSubImage(&graphs_window, 0, ygraphsidim, working_bufferl_8bpp, xgraphsidim, ygraphsidim, IMG_GREY);
  //GLDrawSubImage(&graphs_window, xgraphsidim, ygraphsidim, working_bufferr_8bpp, xgraphsidim, ygraphsidim, IMG_GREY);
  // draw straights showing limits of search
  //GLSetColor(&graphs_window, RGBToRGBA32(0,0,255));
  //GLDrawLine(&graphs_window, 0, top_row - 1, 2 * xgraphsidim, top_row - 1); GLDrawLine(&graphs_window, 0, bottom_row - 1, 2 * xgraphsidim, bottom_row - 1);
  //GLDrawLine(&graphs_window, 0, ygraphsidim + top_row - 1, 2 * xgraphsidim, ygraphsidim + top_row - 1); GLDrawLine(&graphs_window, 0, ygraphsidim + bottom_row - 1, 2 * xgraphsidim, ygraphsidim + bottom_row - 1);
  // color and draw interest buffers
  color_rgba_interest_buffer(rgba_image_blocksr, rgba_image_labelsr, assigned_idsr, assigned_block_idsr, labelsr, assignedr);
  color_rgba_interest_buffer(rgba_image_blocksl, rgba_image_labelsl, assigned_idsl, assigned_block_idsl, labelsl, assignedl);
  // draw the labels onto the correspondent pyramid
  //GLDrawSubImage(&graphs_window, 0, ygraphsidim + top_row, rgba_image_labelsl, xgraphsidim, bottom_row - top_row, IMG_RGBA);
  //GLDrawSubImage(&graphs_window, xgraphsidim, ygraphsidim + top_row, rgba_image_labelsr, xgraphsidim, bottom_row - top_row, IMG_RGBA);
  // draw the blocks both onto the original image
  //GLDrawSubImage(&graphs_window, 0, top_row, rgba_image_blocksl, xgraphsidim, bottom_row - top_row, IMG_RGBA);
  //GLDrawSubImage(&graphs_window, xgraphsidim, top_row, rgba_image_blocksr, xgraphsidim, bottom_row - top_row, IMG_RGBA);
  // draw the list of blocks onto the interest visualized regions
  //GLSetColor(&graphs_window, RGBToRGBA32(255,0,0));
  pblock2 = block_list_l;
  while(pblock2){
    //GLDrawBox(&graphs_window, pblock2->xtop, pblock2->ytop + ygraphsidim, pblock2->xbottom, pblock2->ybottom + ygraphsidim, 0 /* rotated */, 0 /* filled */);
    pblock2 = pblock2->next;
  }
  pblock2 = block_list_r;
  while(pblock2){
    //GLDrawBox(&graphs_window, pblock2->xtop + xgraphsidim, pblock2->ytop + ygraphsidim, pblock2->xbottom + xgraphsidim, pblock2->ybottom + ygraphsidim, 0, 0);
    pblock2 = pblock2->next;
  }

  // commit the visualization
  //GLShowWindow(&graphs_window);
  //GLRefreshWindow(&graphs_window);
  return;
}


// assigned the values to the assigned vector for the ids, but also put in the list of the blocks a new formed entry
void create_and_push_block(int xlowcenter, int ylowcenter, int sizeindex, unsigned char * assigned_vector, int * assigned_block_ids, block ** pblist, int * sizes, int sizes_number){
  int xsize, ysize, xleft, xright, ytop, ybottom, offset, i, j;
  if(sizeindex >= sizes_number) die(" %s - wrong size", __FILE__);
  assigned_block_ids[ last_block_id_assigned ] = 1;
  xsize = sizes[3*sizeindex]; ysize = sizes[3*sizeindex+1];
  xleft = xlowcenter - (xsize/2-1); xright = xlowcenter + (xsize/2+1);
  ybottom = ylowcenter; ytop = ybottom - ysize;
  for(i = xleft; i < xright; i++) for(j = ytop; j < ybottom; j++){ // this should be done after graph matching and only for visualization
    if((i>=0)&&(i<=py_xdim-2)&&(j>=0)&&(j<=py_ydim-2)){ offset = i + j * py_xdim; assigned_vector[ offset ] = last_block_id_assigned; }
  }
  last_block_id_assigned ++;
  // create block and assign values to it
  pblock = Calloc(sizeof(block), 1); 
  pblock->pattern_matched = 0;
  pblock->py_xtopleft = xleft; pblock->py_ytopleft = ytop; pblock->py_xbottomright = xright; pblock->py_ybottomright = ybottom;
  // evaluate image coordinates for block structure
  xleft *= py_factor;  xright *= py_factor;  xright--;
  ytop *= py_factor;  ybottom *= py_factor;  ybottom--;
  pblock->xtop = xleft; pblock->ytop = top_row + ytop; pblock->xbottom = xright; pblock->ybottom = top_row + ybottom;
  pblock->block_id = last_block_id_assigned - 1; pblock->pyramid_pixels = sizes[3*sizeindex+2];
  if(!(*pblist)) (*pblist) = pblock;
  else{ 
    pblock2 = (*pblist); 
    while(pblock2->next){ pblock2 = pblock2->next; } 
    pblock2->next = pblock;
  }
  return;
} // end create_and_push_block

// id#0 is conventionally not assigned and should not enter into the statistics, but returned id#0 if area is empty
int return_dominant_id_for_rectangular_area(int xlowcenter, int ylowcenter, int sizeindex, unsigned char * thelabels, int * sizes, int sizes_number){
  int xsize, ysize, xleft, xright, ytop, ybottom, offset, i, j, dominant, dominant_value;
  memset(id_counter, '\0', 256); // reset counter array of label ids
  if(sizeindex >= sizes_number) die(" %s - wrong size", __FILE__);
  xsize = sizes[3*sizeindex]; ysize = sizes[3*sizeindex+1];
  xleft = xlowcenter - (xsize/2-1); xright = xlowcenter + (xsize/2+1);
  ybottom = ylowcenter; ytop = ybottom - ysize;
  for(i = xleft; i < xright; i++) for(j = ytop; j < ybottom; j++){
    if((i>=0)&&(i<py_xdim-1)&&(j>=0)&&(j<py_ydim-1)){ offset = i + j * py_xdim; id_counter[thelabels[offset]]++; }
  }

  // id#0 (== id not assigned) should not enter the statistics
  dominant = 1; dominant_value = id_counter[ 1 ];
  for(i = 2; i < 256; i++) if( id_counter[ i ] > dominant_value ){ dominant_value =  id_counter[ i ]; dominant = i; }
  // return id#0 only if area is empty
  if(id_counter[dominant]==0) dominant = 0; // the dominant has id#==1 and no count: the area is empty and full of id#0 
  return dominant; // the label id which has the highest number of occurrences in the given rectangular area
} // end return_dominant_id_for_rectangular_area

float return_normalized_symmetry_and_id_in_rectangular_area(int * theid, int xlowcenter, int ylowcenter, int sizeindex, unsigned char * thelabels, unsigned char * assigned, int * baselift, int * sizes, int sizes_number){
  // oss: normalized in the box'area sense (the quotient is the number of pixels)
  // the labels has the same pyramid's sizes and in case one rectangular element is assigned or the rectangle exceeds the label's area, 0 is returned
  // if lower row of the rectangle has no element with an id (label #id) assigned, then return recursively the result for one shifted
  // rectangle towards up and increase base_lift
  int sym_counter, offset, sym_offset, delta_offset, i, j, lower_rectangle_row_without_id, assigned_label_counter;
  float result;
  int xsize, ysize, xleft, xright, ytop, ybottom;                        //                  |
                                                                         //                 *| <- the star denotes (xlowcenter, ylowcenter)
  if(sizeindex >= sizes_number) die(" %s - wrong size", __FILE__);   //                --- 
  // get the current dominant_id for the actual rectangular area of analysis
  (*theid) = return_dominant_id_for_rectangular_area(xlowcenter, ylowcenter-(*baselift), sizeindex, thelabels, sizes, sizes_number);
  if(!(*theid)) return 0.0f; // area without ids assigned (id==0 means no id assigned at all)
  // evaluate rectangular area's border
  xsize = sizes[3*sizeindex]; ysize = sizes[3*sizeindex+1];
  xleft = xlowcenter - (xsize/2-1); xright = xlowcenter + (xsize/2+1);
  ybottom = ylowcenter-(*baselift); ytop = ybottom - ysize;
  // left and top index are comprised in the evaluation
  if((xleft<0)||(xright>py_xdim-1)) return 0; // rectangle out of pyramid's area
  if((ytop<0)||(ybottom>py_ydim-1)) return 0; // rectangle out of pyramid's area
  lower_rectangle_row_without_id = 1;
  for(i = xleft; i < xright; i++) if(thelabels[ i + (ybottom-1) * py_xdim ])lower_rectangle_row_without_id = 0;
  if(lower_rectangle_row_without_id){
    (*baselift)++;
    return return_normalized_symmetry_and_id_in_rectangular_area(theid, xlowcenter, ylowcenter, sizeindex, thelabels, assigned, baselift, sizes, sizes_number);
  }
  assigned_label_counter = 0; 
  for(i=xleft; i<xright; i++) for(j=ytop; j<ybottom; j++){ 
    offset=j*py_xdim+i; 
    if(assigned[offset]) return 0; // this pyramid's element is already assigned to a block
    if(thelabels[offset]==(*theid)) assigned_label_counter++; // count label assigned pyramid element number for symmetry normalization instead of area symmetry normalization
  }
  sym_counter = 0;
  for(i = xleft; i <= xlowcenter; i++)
    for(j = ytop; j < ybottom; j++){
      offset = sym_offset = j * py_xdim;
      offset += i; 
      delta_offset = xlowcenter + 1 + xlowcenter - i;
      sym_offset += delta_offset;
      if((thelabels[offset] == (*theid)) && (thelabels[sym_offset] == (*theid))) sym_counter++;
      // try decreasing sym_counter if the id is not the same
    }
  result = (float) sym_counter / (float) sizes[3*sizeindex+2];
  if(assigned_label_counter * penalization_factor < sizes[3*sizeindex+2]) return (float)result/2.0f; // if not at least a fifth of the region has the dominant id set, penalize it
  return result;
} // end return_normalized_symmetry_for_given_id_in_rectangular_area


void graphs_button_pressed(FL_OBJECT * fl_obj, long data){
  int i, j;


  switch(data){
  case MEAN_BUTTON_ID:
    // ll_media(working_bufferl_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim);
    draw_output();
    break;
  case MORPH_BUTTON_ID:
    i = fl_get_choice(morfologia_choice);
    j = -1;
    //if(i==it_no_erosione) j = OP_TYPE_EROSIONE; 
    //if(i==it_no_espansione) j = OP_TYPE_ESPANSIONE;
    //if(i==it_no_apertura) j = OP_TYPE_APERTURA;
    //if(i==it_no_chiusura) j = OP_TYPE_CHIUSURA;
    // ll_morfologia_matematica_bw(working_bufferl_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim, structuring, /*0xC0*/ 0xFF, j);
    draw_output();
    break;
  case EDGE_BUTTON_ID:
    /* vertical edge and closure with 3x3 square structuring element */
    //    ll_media(working_bufferl_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim); //?
    memset(working_bufferl_8bpp, 0, xgraphsidim * ygraphsidim);
    // ll_vertical_edges(original_bufferl_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim, 255);

    memset(storage_buffer_8bpp, 0, xgraphsidim * ygraphsidim);
    // ll_morfologia_matematica_bw(storage_buffer_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim, structuring, 0xFF, /* OP_TYPE_CHIUSURA */ -1);
    memcpy(working_bufferl_8bpp, storage_buffer_8bpp, xgraphsidim * ygraphsidim);

    draw_output();
    break;
  case CLEAR_BUTTON_ID:
    clear_isolated_in_buffer_on_square_basis_depending_on_count(working_bufferl_8bpp, pyramidl, xgraphsidim, ygraphsidim, pyramid_element_trigger_threshold);
    draw_output();
    break;
  default:
    break;
  }
  

  


  return;
} /* end annotation_button_pressed */

void preelaboration(unsigned char * input, unsigned char * output, unsigned char * pyramid, int xdim, int ydim){ // warning: uses storage buffer
  /* vertical edge and closure with 3x3 squared structuring element */
  //    ll_media(working_bufferl_8bpp, working_bufferl_8bpp, xgraphsidim, ygraphsidim); //?
  memset(output, 0, xdim * ydim);
  // ll_vertical_edges(input, output, xdim, ydim, 255); // value of present v_edge is 255=0xFF
  memset(storage_buffer_8bpp, 0, xdim * ydim);
  // ll_morfologia_matematica_bw(storage_buffer_8bpp, output, xdim, ydim, structuring /* 3x3 squared */, 0xFF, /* OP_TYPE_CHIUSURA */ -1);
  memcpy(output, storage_buffer_8bpp, xdim * ydim);
  clear_isolated_in_buffer_on_square_basis_depending_on_count(output, pyramid, xdim, ydim, pyramid_element_trigger_threshold);
  return;
} // end preelaboration

// using only box_sizes[] and box_sizes_number
int possible_piling(int theid, int xfocus, int yfocus, unsigned char * labels, unsigned char * assigned, int * assigned_block_ids, int piling_index, block ** pblist){
  // xleft is touched (comprises image area associated with the rectangle, and ytop too, but not ybottom
  int i, j, sizeindex, sizeindex_best, xsize, ysize, xleft, xright, ytop, ybottom, offset, count, dominant_id_of_the_area, id_to_use, max_id;
  float normalized_areal_coperture, max_normalized_areal_coperture;
  max_id = sizeindex_best = -1; max_normalized_areal_coperture = -1;
  for(sizeindex = box_sizes_number - 1; sizeindex >= 0; sizeindex --){ // check for each size index
    xsize = box_sizes[3*sizeindex]; ysize = box_sizes[3*sizeindex+1];
    xleft = xfocus - (xsize/2-1); xright = xfocus + (xsize/2+1);
    ybottom = yfocus; ytop = ybottom - ysize;
    if((xleft < 0) || (xright > py_xdim - 1) || (ytop < 0) || (ybottom > py_ydim - 1)) continue;
    // check for dominant id... use another if winning the areal comparison, and in that case reset the piling id and recursively try another piling
    id_to_use = theid; // original one from the lower blocks
    dominant_id_of_the_area = return_dominant_id_for_rectangular_area(xfocus, yfocus, sizeindex, labels, box_sizes, box_sizes_number);
    if(dominant_id_of_the_area) // if different from id#0 representing an empty label id area
      if(dominant_id_of_the_area != id_to_use) id_to_use = dominant_id_of_the_area;
    // start the comparison for the area
    count = 0;
    for(i = xleft; i < xright; i ++) for(j = ytop; j < ybottom; j ++){ 
      offset = i + j * py_xdim; 
      if(assigned[offset]) goto THIS_IS_NOT_OK; // this pyramid's element is already assigned to a block so avoid it
      if(labels[offset] == id_to_use) count++; 
    }
    normalized_areal_coperture = (float) count / (float) box_sizes[3*sizeindex+2];
    if(normalized_areal_coperture > max_normalized_areal_coperture){ 
      sizeindex_best = sizeindex; max_normalized_areal_coperture = normalized_areal_coperture; max_id = id_to_use;
    }
  THIS_IS_NOT_OK:
    count++; // to suppress "deprecated" warning
  } // end check for each size index
  if(sizeindex_best != -1){
    if( max_normalized_areal_coperture > aeral_piling_threshold ){ // try to vary this coefficient
      create_and_push_block(xfocus, yfocus, sizeindex_best, assigned, assigned_block_ids, pblist, box_sizes, box_sizes_number);
      if( max_id != theid ) piling_index = 0; // if changes the id, then reset the piling index to zero, so a new pile will start with one
      if( piling_index <= 2 ){ 
	int piled;
	piling_index ++;
	// OSS: recursive piling require NO JOLLY, but an actual box (BLOCK)
	// central piling
	piled = possible_piling(max_id, xfocus, yfocus - box_sizes[3*sizeindex_best+1], labels, assigned, assigned_block_ids, piling_index, pblist); 
	// lateral piling (for now only left and right by one, with left having the priority)
	if(!piled) piled = possible_piling(max_id, xfocus - 1, yfocus - box_sizes[3*sizeindex_best+1], labels, assigned, assigned_block_ids, piling_index, pblist); 
	if(!piled) possible_piling(max_id, xfocus + 1, yfocus - box_sizes[3*sizeindex_best+1], labels, assigned, assigned_block_ids, piling_index, pblist); 
      } // end if piling_index <= 2
      return 1; // since this but not the recurively called pile function has assigned one block area
    }
  } // end if sizeindex_best != -1
  return 0; // not_piled: used from the calling functions
} // end possible_piling

// this functions assigns rectangular region with the last_block_id_assigned in the assigned vector, depending on the value of the labels vector
void assign_blocks(int * assigned_ids, unsigned char * labels, unsigned char * assigned, int * assigned_block_ids, block ** pblist){
  int x_evaluation, y_evaluation, decreasing_size, max_sym_size, base_lift, max_sym_base_lift, returned_id, max_sym_id, x_ev_left, x_ev_right;
  int x_empty_check_left, x_empty_check_right, lower_area_without_id, index;
  float max_sym, returned_sym;
  memset(assigned, '\0', py_xdim * py_ydim);
  last_block_id_assigned = 10; // the initial value of the ge_init function
  x_ev_left = box_sizes[0]/2 - 1; x_ev_right = py_xdim - 2 - box_sizes[0]/2;
  // box_sizes[0] is the x dimension of the smallest box (always in pyramid's coordinates), while box_sizes[1] is the y dimension of the smallest box
  for(y_evaluation = py_ydim-2; y_evaluation > box_sizes[1]-1; y_evaluation --)
    for(x_evaluation = x_ev_left; x_evaluation <= x_ev_right; x_evaluation ++){ // must go from left to right, BUT starting from the bottom and coming up
      // x_ev and y_ev are the middle lower reference point
      // check if lower band is not assigned: in that case jump directly to another focus point
      lower_area_without_id = 1;
      x_empty_check_left = x_evaluation - (largest_box_half_width - 1); if(x_empty_check_left < 0) x_empty_check_left = 0;
      x_empty_check_right = x_evaluation + (largest_box_half_width + 1); if(x_empty_check_right -1 > py_xdim - 2) x_empty_check_right = py_xdim - 1;
      for(index = x_empty_check_left; index < x_empty_check_right; index++)
	if( labels[index + (y_evaluation-1) /* necessary: bottom is not touched */ * py_xdim ] ) lower_area_without_id = 0;
      if(lower_area_without_id) continue;
      // evaluate symmetry for the found focus point with labels
      max_sym_size = box_sizes_number - 1; 
      max_sym_base_lift = 0; 
      max_sym = return_normalized_symmetry_and_id_in_rectangular_area(&max_sym_id, x_evaluation,y_evaluation, max_sym_size, labels, assigned, &max_sym_base_lift, box_sizes, box_sizes_number);
      base_lift = max_sym_base_lift;
      for(decreasing_size = box_sizes_number - 2; decreasing_size >= 0; decreasing_size --){ // foreach possible box size
	returned_sym = return_normalized_symmetry_and_id_in_rectangular_area(&returned_id, x_evaluation, y_evaluation, decreasing_size, labels, assigned, &base_lift, box_sizes, box_sizes_number);
	if(returned_sym > max_sym){ max_sym = returned_sym; max_sym_size = decreasing_size; max_sym_id = returned_id; max_sym_base_lift = base_lift; }
      }
      if(max_sym > threshold_sym){
	int piled;
	create_and_push_block(x_evaluation, y_evaluation - max_sym_base_lift, max_sym_size, assigned, assigned_block_ids, pblist, box_sizes, box_sizes_number);
	// central piling
	piled = possible_piling(max_sym_id, x_evaluation, y_evaluation - max_sym_base_lift - box_sizes[3*max_sym_size+1], labels, assigned, assigned_block_ids, 1 /* piling index */, pblist);
	// lateral piling (for now only left and right by one, with left having the priority)
	if(!piled)
	  piled = possible_piling(max_sym_id, x_evaluation - 1, y_evaluation - max_sym_base_lift - box_sizes[3*max_sym_size+1], labels, assigned, assigned_block_ids, 1, pblist);
	if(!piled)
	  possible_piling(max_sym_id, x_evaluation + 1, y_evaluation - max_sym_base_lift - box_sizes[3*max_sym_size+1], labels, assigned, assigned_block_ids, 1, pblist);
	// for now vertical piling displacement is not considered since it's not probable that blokkization is separated vertically, so this branch ends now
      }
    } // end scan through the interest area

  // START SEARCH for JOLLIES
  x_ev_left = jolly_sizes[0]/2 - 1; x_ev_right = py_xdim - 2 - box_sizes[0]/2;
  for(y_evaluation = py_ydim-2; y_evaluation > jolly_sizes[1]-1; y_evaluation--)
    for(x_evaluation = x_ev_left; x_evaluation <= x_ev_right; x_evaluation ++){ // same order as before, because jollies are decreasing in x size
      lower_area_without_id = 1;
      x_empty_check_left = x_evaluation - (largest_jolly_half_width - 1); if(x_empty_check_left < 0) x_empty_check_left = 0;
      x_empty_check_right = x_evaluation + (largest_jolly_half_width + 1); if (x_empty_check_right - 1 > py_xdim - 2) x_empty_check_right = py_xdim - 1;
      for(index = x_empty_check_left; index < x_empty_check_right; index++)
	if( labels[index + (y_evaluation-1) /* bottom not touched */ * py_xdim ] ) lower_area_without_id = 0;
      if(lower_area_without_id) continue;
      // evaluate symmetry for the found focus point for jollies with labels, but wait jolly confirmation by piling for setting assinged vector
      max_sym_size = jolly_sizes_number - 1;
      max_sym_base_lift = 0;
      max_sym = return_normalized_symmetry_and_id_in_rectangular_area(&max_sym_id, x_evaluation,y_evaluation, max_sym_size, labels, assigned, &max_sym_base_lift, jolly_sizes, jolly_sizes_number);
      base_lift = max_sym_base_lift;
      for(decreasing_size = jolly_sizes_number - 2; decreasing_size >= 0; decreasing_size --){ // foreach possible jolly size
	returned_sym = return_normalized_symmetry_and_id_in_rectangular_area(&returned_id, x_evaluation, y_evaluation, decreasing_size, labels, assigned, &base_lift, jolly_sizes, jolly_sizes_number);
	if(returned_sym > max_sym){ max_sym = returned_sym; max_sym_size = decreasing_size; max_sym_id = returned_id; max_sym_base_lift = base_lift; }
      }
      if(max_sym > jolly_threshold_sym){ // threshold for jollies is different than the one for ordinary blocks
	int piled;
	piled = possible_piling(max_sym_id, x_evaluation, y_evaluation - max_sym_base_lift - jolly_sizes[3*max_sym_size+1], labels, assigned, assigned_block_ids, 1, pblist);
	if(piled) 
	  create_and_push_block(x_evaluation, y_evaluation - max_sym_base_lift, max_sym_size, assigned, assigned_block_ids, pblist, jolly_sizes, jolly_sizes_number);
      }
    } // end scan through the interest area for jollies
  // END SEARCH for JOLLIES
  return;
} // end assign_blocks

void * ge_proc(void * parm){

  current_frame = 0; // VAL_GetFrameCounter(CPB_FRAMECOUNTER_ADI);
  // VAL_CpyFrameBufferResized(original_bufferl_8bpp, FB_LEFT, xgraphsidim, ygraphsidim);
  // VAL_CpyFrameBufferResized(original_bufferr_8bpp, FB_RIGHT, xgraphsidim, ygraphsidim);
  
  if(block_list_l){ pblock = block_list_l; while(pblock){ pblock2 = pblock; pblock = pblock->next; Free(pblock2); } block_list_l = NULL; }
  if(block_list_r){ pblock = block_list_r; while(pblock){ pblock2 = pblock; pblock = pblock->next; Free(pblock2); } block_list_r = NULL; }
  
  preelaboration(original_bufferl_8bpp, working_bufferl_8bpp, pyramidl, xgraphsidim, ygraphsidim);
  preelaboration(original_bufferr_8bpp, working_bufferr_8bpp, pyramidr, xgraphsidim, ygraphsidim);
  
  /* oss: threshold 0xF0 and 0xE0 per la morfologia in espansione e chiusura */

  /* labels assignement */
  assign_labels(working_bufferl_8bpp, assigned_ids_counterl, assigned_idsl, labelsl, pyramidl);
  assign_labels(working_bufferr_8bpp, assigned_ids_counterr, assigned_idsr, labelsr, pyramidr);

  /* block ids assignement */
  assign_blocks(assigned_idsl /* 0=no 1=yes*/, labelsl /* the ids */, assignedl /* the block characterization map */, assigned_block_idsl, & block_list_l);
  assign_blocks(assigned_idsr, labelsr, assignedr, assigned_block_idsr, & block_list_r);

  /* graph_matching and block ids collaption (with list starting from three element nodes, having the priority, and coming back) */
  graph_match_exhaustive(limage_graph, pattern_graph_3, assigned_block_idsl, assignedl, block_list_l); // build image graph, pattern match with graphs and collapse block ids in assigned
  graph_match_exhaustive(rimage_graph, pattern_graph_3, assigned_block_idsr, assignedr, block_list_r);


  // output for now draws the labels, then the "and" between pyramid's id and assigned blocks
  draw_output();
  return NULL;
}

void sliders_changed(FL_OBJECT * obj, long value){
  switch(value){
  case 1: // update pyramid_element_trigger_threshold
    pyramid_element_trigger_threshold = (int) fl_get_slider_value(obj);
    printf(" %s pyramid_element_trigger_threshold set to %d \n", __FILE__, pyramid_element_trigger_threshold);
    break;
  case 2: // update min_cluster_elements
    min_cluster_elements = (int) fl_get_slider_value(obj);
    printf(" %s min_cluster_elements set to %d \n", __FILE__, min_cluster_elements);
    break;
  case 3: // update penalization_factor
    penalization_factor = (int) fl_get_slider_value(obj);
    printf(" %s penalization_factor set to %d \n", __FILE__, penalization_factor);
    break;
  case 4: // update threshold_sym
    threshold_sym = (float) fl_get_slider_value(obj);
    printf(" %s threshold_sym set to %f \n", __FILE__, threshold_sym);
    break;
  case 5: // update aeral_piling_threshold
    aeral_piling_threshold = (float) fl_get_slider_value(obj);
    printf(" %s aeral_piling_threshold set to %f \n", __FILE__, aeral_piling_threshold);
    break;
  case 6: // update jolly_threshold_sym
    jolly_threshold_sym = (float) fl_get_slider_value(obj);
    printf(" %s jolly_threshold_sym set to %f \n", __FILE__, jolly_threshold_sym);
    break;
  case 7: // update py_factor
    py_factor = (int) fl_get_slider_value(obj);
    printf(" %s py_factor set to %d \n", __FILE__, py_factor);
    
    // recalculate everything depending onto py_factor
    top_row = 0;
    while(top_row < 0.05 * ygraphsidim) top_row += py_factor;
    bottom_row = top_row + py_factor;
    while(bottom_row < 0.65 * ygraphsidim) bottom_row += py_factor;
    py_xdim = 1 + xgraphsidim / py_factor;
    py_ydim = 1 + (bottom_row-top_row) / py_factor;

    // changed py_xdim py_ydim top_row bottom_row, so reallocate everything that depended onto those
    Free(rgba_image_labelsl); Free(rgba_image_labelsr); Free(rgba_image_blocksl); Free(rgba_image_blocksr); Free(pyramidl); Free(pyramidr);
    Free(labelsl); Free(labelsr); Free(assignedl); Free(assignedr);
    
    rgba_image_labelsl = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
    rgba_image_labelsr = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
    rgba_image_blocksl = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
    rgba_image_blocksr = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
    pyramidl = Calloc( py_xdim * py_ydim, 1 );
    pyramidr = Calloc( py_xdim * py_ydim, 1 );
    labelsl = Calloc( py_xdim * py_ydim, 1 );
    labelsr = Calloc( py_xdim * py_ydim, 1 );
    assignedl = Calloc( py_xdim * py_ydim, 1 );
    assignedr = Calloc( py_xdim * py_ydim, 1 );

    break;
  default:
    break;
  }
  return;
} // end sliders_changed

void ge_init(void){ // graphs elaboration
  int init_counter;
  // FL_OBJECT * fl_object;
  xgraphsidim = 768; // TheAD.XIDim * VAL_GetPixelAspectRatio();
  ygraphsidim = 576; // TheAD.YIDim;

  // the next two parameters vary together in order to improve the efficiency of the algorithm
  jolly_threshold_sym = 0.35;
  py_factor = 6;
  // end of covarying parameters

  pattern_graph_1 = pattern_graph_2 = pattern_graph_3 = limage_graph = rimage_graph = NULL;
  initialize_pattern_graphs();
  initialize_image_graph(& limage_graph); initialize_image_graph(& rimage_graph);

  /* mappa di colori predefinita a mano */
  colormap[0][0] = 255; colormap[0][1] = 0; colormap[0][2] = 0;
  colormap[1][0] = 200; colormap[1][1] = 100; colormap[1][2] = 100;
  colormap[2][0] = 0; colormap[2][1] = 0; colormap[2][2] = 255;
  colormap[3][0] = 100; colormap[3][1] = 200; colormap[3][2] = 100;
  colormap[4][0] = 0; colormap[4][1] = 255; colormap[4][2] = 0;
  colormap[5][0] = 100; colormap[5][1] = 200; colormap[5][2] = 255;
  colormap[6][0] = 100; colormap[6][1] = 200; colormap[6][2] = 200;
  colormap[7][0] = 50; colormap[7][1] = 100; colormap[7][2] = 200;
  colormap[8][0] = 230; colormap[8][1] = 80; colormap[8][2] = 20;
  colormap[9][0] = 210; colormap[9][1] = 10; colormap[9][2] = 50;
  colormap[10][0] = 20; colormap[10][1] = 20; colormap[10][2] = 200;
  colormap[11][0] = 30; colormap[11][1] = 255; colormap[11][2] = 80;
  colormap[12][0] = 70; colormap[12][1] = 70; colormap[12][2] = 180;
  colormap[13][0] = 170; colormap[13][1] = 200; colormap[13][2] = 210;
  colormap[14][0] = 0; colormap[14][1] = 180; colormap[14][2] = 180;
  colormap[15][0] = 10; colormap[15][1] = 20; colormap[15][2] = 90;
  colormap[16][0] = 30; colormap[16][1] = 50; colormap[16][2] = 190;
  colormap[17][0] = 0; colormap[17][1] = 90; colormap[18][2] = 90;
  colormap[18][0] = 40; colormap[18][1] = 80; colormap[18][2] = 50;
  colormap[19][0] = 90; colormap[19][1] = 90; colormap[19][2] = 10;
  colormap[20][0] = 25; colormap[20][1] = 85; colormap[20][2] = 135;
  colormap[21][0] = 120; colormap[21][1] = 140; colormap[21][2] = 180;
  colormap[22][0] = 5; colormap[22][1] = 15; colormap[22][2] = 185;
  colormap[23][0] = 10; colormap[23][1] = 100; colormap[23][2] = 95;
  colormap[24][0] = 100; colormap[24][1] = 110; colormap[24][2] = 175;
  colormap[25][0] = 25; colormap[25][1] = 75; colormap[25][2] = 55;
  colormap[26][0] = 10; colormap[26][1] = 80; colormap[26][2] = 70;
  colormap[27][0] = 240; colormap[27][1] = 220; colormap[27][0] = 200;
  colormap[28][0] = 170; colormap[28][1] = 150; colormap[18][2] = 130;
  colormap[29][0] = 60; colormap[29][1] = 70; colormap[29][2] = 140;
  colormap[30][0] = 160; colormap[30][1] = 170; colormap[30][2] = 180;
  colormap[31][0] = 45; colormap[31][1] = 55; colormap[31][2] = 215;
  colormap[32][0] = 95; colormap[32][1] = 30; colormap[32][2] = 210;
  colormap[33][0] = 185; colormap[33][1] = 165; colormap[33][2] = 5;
  colormap[34][0] = 75; colormap[34][1] = 140; colormap[34][2] = 98;
  colormap[35][0] = 89; colormap[35][1] = 123; colormap[35][2] = 213;
  colormap[36][0] = 11; colormap[36][1] = 245; colormap[36][2] = 72;
  colormap[37][0] = 92; colormap[37][1] = 195; colormap[37][2] = 240;
  colormap[38][0] = 190; colormap[38][1] = 56; colormap[38][2] = 29;
  colormap[39][0] = 210; colormap[39][1] = 14; colormap[39][2] = 21;
  colormap[40][0] = 27; colormap[40][1] = 98; colormap[40][2] = 142;
  colormap[41][0] = 74; colormap[41][2] = 139; colormap[41][2] = 214;
  colormap[42][0] = 67; colormap[42][1] = 91; colormap[42][2] = 159;
  colormap[43][0] = 82; colormap[43][1] = 143; colormap[43][2] = 76;
  colormap[44][0] = 16; colormap[44][1] = 94; colormap[44][2] = 82;
  colormap[45][0] = 123; colormap[45][1] = 129; colormap[45][2] = 203;
  colormap[46][0] = 202; colormap[46][1] = 187; colormap[46][2] = 43;
  colormap[47][0] = 82; colormap[47][1] = 95; colormap[47][2] = 172;
  colormap[48][0] = 2; colormap[48][1] = 102; colormap[48][2] = 202;
  colormap[49][0] = 80; colormap[49][1] = 90; colormap[49][2] = 100;
  colormap[50][0] = 110; colormap[50][1] = 120; colormap[50][2] = 130;
  colormap[51][0] = 140; colormap[51][1] = 150; colormap[51][2] = 86;
  for(init_counter=0; init_counter < 52; init_counter++){ colormap[init_counter+52][0] = colormap[init_counter][0]; colormap[init_counter+52][1] = colormap[init_counter][1]; colormap[init_counter+52][2] = colormap[init_counter][2]; }
  for(init_counter=0; init_counter < 52; init_counter++){ colormap[init_counter+52+52][0] = colormap[init_counter][0]; colormap[init_counter+52+52][1] = colormap[init_counter][1]; colormap[init_counter+52+52][2] = colormap[init_counter][2]; }
  for(init_counter=0; init_counter < 52; init_counter++){ colormap[init_counter+52+52+52][0] = colormap[init_counter][0]; colormap[init_counter+52+52+52][1] = colormap[init_counter][1]; colormap[init_counter+52+52+52][2] = colormap[init_counter][2]; }
  for(init_counter=0; init_counter < 45; init_counter++){ colormap[init_counter+52+52+52+52][0] = colormap[init_counter][0]; colormap[init_counter+52+52+52+52][1] = colormap[init_counter][1]; colormap[init_counter+52+52+52+52][2] = colormap[init_counter][2]; } 
  colormap_dimension = 52+52+52+52+45; // 253 for now

  block_list_l = block_list_r = pblock = pblock2 = NULL;

  top_row = 0;
  while(top_row < 0.05 * ygraphsidim) top_row += py_factor;
  bottom_row = top_row + py_factor;
  while(bottom_row < 0.65 * ygraphsidim) bottom_row += py_factor;
  py_xdim = 1 + xgraphsidim / py_factor;
  py_ydim = 1 + (bottom_row-top_row) / py_factor;
  pyramid_element_trigger_threshold = 4; // non empty elements in original working image to set pyramid to "on"
  min_cluster_elements = 5; // if a cluster of a given ids has a count of pyramid "on" components less than this, it is automatically deleted
  for(init_counter = 0; init_counter < box_sizes_number - 1; init_counter ++){
    if((box_sizes[3*init_counter] >= box_sizes[3*(init_counter+1)]) || (box_sizes[3*init_counter+1] > box_sizes[3*(init_counter+1)+1])) // maybe y strictly increasing
      die(" %s - box sizes not ordered", __FILE__);
    if(box_sizes[3*init_counter] %2 != 0) die(" %s - x box sizes should be even, not odd", __FILE__);
  }
  for(init_counter = 0; init_counter < box_sizes_number; init_counter ++)
    box_sizes[3*init_counter+2] = box_sizes[3*init_counter] * box_sizes[3*init_counter+1];
  for(init_counter = 0; init_counter < jolly_sizes_number - 1; init_counter ++){
    if((jolly_sizes[3*init_counter] >= jolly_sizes[3*(init_counter+1)]) || (jolly_sizes[3*init_counter+1] > jolly_sizes[3*(init_counter+1)+1])) // maybe y strictly inc.
      die(" %s - jolly sizes not ordered", __FILE__);
    if(jolly_sizes[3*init_counter] %2 != 0) die(" %s - x jolly sizes should be even, not odd", __FILE__);
  }
  for(init_counter = 0; init_counter < jolly_sizes_number; init_counter ++)
    jolly_sizes[3*init_counter+2] = jolly_sizes[3*init_counter] * jolly_sizes[3*init_counter+1];
  largest_box_half_width = box_sizes[ 3 * (box_sizes_number - 1) ] / 2;
  largest_jolly_half_width = jolly_sizes[ 3 * (jolly_sizes_number - 1) ] / 2;
  last_block_id_assigned = 10; // just to start far from zero
  penalization_factor = 5;
  threshold_sym = 0.3;
  aeral_piling_threshold = 0.1;
  
  original_bufferl_8bpp = Calloc( xgraphsidim * ygraphsidim, 1 );
  original_bufferr_8bpp = Calloc( xgraphsidim * ygraphsidim, 1 );
  storage_buffer_8bpp = Calloc( xgraphsidim * ygraphsidim, 1 );
  working_bufferl_8bpp = Calloc( xgraphsidim * ygraphsidim, 1 );
  working_bufferr_8bpp = Calloc( xgraphsidim * ygraphsidim, 1 );
  rgba_image_labelsl = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
  rgba_image_labelsr = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
  rgba_image_blocksl = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
  rgba_image_blocksr = Calloc( xgraphsidim * (bottom_row - top_row), 4 );
  pyramidl = Calloc( py_xdim * py_ydim, 1 );
  pyramidr = Calloc( py_xdim * py_ydim, 1 );
  labelsl = Calloc( py_xdim * py_ydim, 1 );
  labelsr = Calloc( py_xdim * py_ydim, 1 );
  assignedl = Calloc( py_xdim * py_ydim, 1 );
  assignedr = Calloc( py_xdim * py_ydim, 1 );
/*
  graphs_form = fl_bgn_form(FL_EMBOSSED_BOX, GRAPH_FORM_WIDTH, GRAPH_FORM_HEIGHT);

  fl_object = fl_add_button(FL_NORMAL_BUTTON, 2, 2, GRAPH_BUTTON_WIDTH, GRAPH_BUTTON_HEIGHT, "mean");
  fl_set_object_callback(fl_object, graphs_button_pressed, MEAN_BUTTON_ID);
  fl_object = fl_add_button(FL_NORMAL_BUTTON, 2, 2+GRAPH_BUTTON_HEIGHT, GRAPH_BUTTON_WIDTH, GRAPH_BUTTON_HEIGHT, "Emp(5clus)");
  fl_set_object_callback(fl_object, graphs_button_pressed, EMPTY_BUTTON_ID);
  fl_object = fl_add_button(FL_NORMAL_BUTTON, 2+GRAPH_BUTTON_WIDTH, 2, GRAPH_BUTTON_WIDTH, GRAPH_BUTTON_HEIGHT, "Morph");
  fl_set_object_callback(fl_object, graphs_button_pressed, MORPH_BUTTON_ID);
  fl_object = fl_add_button(FL_NORMAL_BUTTON, 2+GRAPH_BUTTON_WIDTH, 2+GRAPH_BUTTON_HEIGHT, GRAPH_BUTTON_WIDTH, GRAPH_BUTTON_HEIGHT, "Edges");
  fl_set_object_callback(fl_object, graphs_button_pressed, EDGE_BUTTON_ID);
  fl_object = fl_add_button(FL_NORMAL_BUTTON, 2+GRAPH_BUTTON_WIDTH, 2+2*GRAPH_BUTTON_HEIGHT, GRAPH_BUTTON_WIDTH, GRAPH_BUTTON_HEIGHT, "clear");
  fl_set_object_callback(fl_object, graphs_button_pressed, CLEAR_BUTTON_ID);
  // put slider for py factor
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT, "py factor");
  fl_set_slider_bounds(fl_object, 3.0, 15.0);
  fl_set_slider_step(fl_object, 1.0);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);
  fl_set_object_callback(fl_object, sliders_changed, 7);
  fl_set_slider_value(fl_object, (double) py_factor);
  // put slider for clear threshold
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+2*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT,"clear threshold");
  fl_set_slider_bounds(fl_object, 1.0, 8.0);
  fl_set_slider_step(fl_object, 1.0);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);  
  fl_set_object_callback(fl_object, sliders_changed, 1);
  fl_set_slider_value(fl_object, (double) pyramid_element_trigger_threshold);
  // put slider for min cluster elements
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+4*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT,"min clust elems");
  fl_set_slider_bounds(fl_object, 1.0, 10.0);
  fl_set_slider_step(fl_object, 1.0);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);  
  fl_set_object_callback(fl_object, sliders_changed, 2);
  fl_set_slider_value(fl_object, (double) min_cluster_elements);
  // put slider for penalization factor (halving the returned symmetry for label ids#)
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+6*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT, "penalization factor");
  fl_set_slider_bounds(fl_object, 1.0, 10.0);
  fl_set_slider_step(fl_object, 1.0);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);
  fl_set_object_callback(fl_object, sliders_changed, 3);
  fl_set_slider_value(fl_object, (double) penalization_factor);
  // put slider for threshold sym (deciding when a block is present into a particular pyramid area)
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+8*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT, "sym threshold");
  fl_set_slider_bounds(fl_object, 0.05, 0.95);
  fl_set_slider_step(fl_object, 0.05);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);
  fl_set_object_callback(fl_object, sliders_changed, 4);
  fl_set_slider_value(fl_object, (double) threshold_sym);
  // put slider for jolly threshold sym (deciding when a jolly is present into a particular pyramid area -> confirmed only after a matched piling)
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+10*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT, "jolly sym thr");
  fl_set_slider_bounds(fl_object, 0.05, 0.95);
  fl_set_slider_step(fl_object, 0.05);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);
  fl_set_object_callback(fl_object, sliders_changed, 6);
  fl_set_slider_value(fl_object, (double) jolly_threshold_sym);
  // put slider for aeral piling threshold (deciding if a block should be piled with the same block id# over another block)
  fl_object = fl_add_valslider(FL_HOR_BROWSER_SLIDER, 2, 2+3*GRAPH_BUTTON_HEIGHT+12*GRAPH_SLIDER_HEIGHT, 2 * GRAPH_BUTTON_WIDTH, GRAPH_SLIDER_HEIGHT, "aeral piling thr");
  fl_set_slider_bounds(fl_object, 0.05, 0.95);
  fl_set_slider_step(fl_object, 0.05);
  fl_set_slider_return(fl_object, FL_RETURN_END_CHANGED);
  fl_set_object_callback(fl_object, sliders_changed, 5);
  fl_set_slider_value(fl_object, (double) aeral_piling_threshold);
  // put selector for morphological operations
  morfologia_choice = fl_add_choice(FL_NORMAL_CHOICE, 2, 2+3*GRAPH_BUTTON_HEIGHT+14*GRAPH_SLIDER_HEIGHT, GRAPH_CHOICE_WIDTH, GRAPH_CHOICE_HEIGHT, "morfologia");
  fl_clear_choice(morfologia_choice);
  it_no_erosione = fl_addto_choice(morfologia_choice, "erosione");
  it_no_espansione = fl_addto_choice(morfologia_choice, "espansione");
  it_no_apertura = fl_addto_choice(morfologia_choice, "apertura");
  it_no_chiusura = fl_addto_choice(morfologia_choice, "chiusura");

  fl_end_form();

  //GLCreateWindow(&graphs_window);
  //GLSetWindowTitle(&graphs_window, "Edges Win");
  //GLSetWindowBaseSize(&graphs_window, 2 * xgraphsidim, 2 * ygraphsidim);
  //GLSetWindowSize(&graphs_window, 2 * xgraphsidim, 2 * ygraphsidim);
  //GLSetWindowPosition(&graphs_window,1,1);
  //GLSetBlend(&graphs_window, BLEND_ALPHA);
  //GLClearWindow(&graphs_window);

  //fl_show_form(graphs_form, FL_PLACE_CENTER, FL_TRANSIENT, "Graph Command Interface");

  printf(" %s - end ge_init\n", __FILE__); */
} /* end ge_init */
void Free(int some_kind_of_pointer){}
void ge_close(void){
  // GLDestroyWindow(&graphs_window);
  // fl_hide_form(graphs_form);
  Free(storage_buffer_8bpp);
  Free(working_bufferl_8bpp);
  Free(working_bufferr_8bpp);
  Free(assignedl);
  Free(assignedr);
  Free(original_bufferl_8bpp);
  Free(original_bufferr_8bpp);
  Free(pyramidl);
  Free(pyramidr);
  Free(labelsl);
  Free(labelsr);
  Free(rgba_image_labelsl);
  Free(rgba_image_labelsr);
  Free(rgba_image_blocksl);
  Free(rgba_image_blocksr);
  Free(assignedl);
  Free(assignedr);
  deallocate_pattern_graphs();
  clear_graph(limage_graph);
  clear_graph(rimage_graph);
  return;
} /* end ge_close */

/* collapse the second id (b) to the first id (a) */
void collapse_ids(char a, char b, unsigned char * labels){
  int x_py, y_py;
  if(a==b) return;
  for(y_py = 0; y_py < py_ydim-1; y_py++)
    for(x_py = 0; x_py < py_xdim-1; x_py++)
      if(labels[y_py*py_xdim+x_py]==b)
	labels[y_py*py_xdim+x_py] = a;
  return;
}
/* end collapse_ids */

void recursively_assign_labels(int x, int y, int id, unsigned char * labels, unsigned char * pyramid, int * assigned_ids_counter){
  int where;
  if((x<0)||(x>py_xdim-2)||(y<0)||(y>py_ydim-2)) return;
  where = y*py_xdim+x; // here
  if(pyramid[where]!=255) return;
  labels[where] = id;
  assigned_ids_counter[id]++;

  if(x+1<=py_xdim-2){ // you can go right
    where = y*py_xdim+x+1; //right
    if(pyramid[where]==255){
      if(labels[where]==0) recursively_assign_labels(x+1, y, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  } // end you can go right
  if(x-1>=0){ // you can go left
    where = y*py_xdim+x-1; //left
    if(pyramid[where]==255){
      if(labels[where]==0) recursively_assign_labels(x-1, y, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  } // end you can go left
  if(y-1>=0){ // you can go up only
    where = (y-1)*py_xdim+x; // up only
    if(pyramid[where]==255){
      if(labels[where]==0) recursively_assign_labels(x, y-1, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  }
  if(y+1<=py_ydim-2){ // you can go down only
    where = (y+1)*py_xdim+x; // down only
    if(pyramid[where]==255){
      if(labels[where]==0) recursively_assign_labels(x, y+1, id, labels, pyramid, assigned_ids_counter);
      else collapse_ids(id, labels[where], labels);
    }
  }
  return;
}
/* end recursively_assign_labels */

void assign_labels(unsigned char * buffer_8bpp, int * assigned_ids_counter, int * assigned_ids, unsigned char * labels, unsigned char * pyramid){
  int offset, last_id_assigned, id, x_pyramid, y_pyramid, x_im, y_im, im_off;
  for(offset = 0; offset < py_xdim * py_ydim; offset ++) labels[offset] = 0;
  for(offset = 0; offset < 256; offset++)
    assigned_ids_counter[offset] = assigned_ids[offset] = 0;
  last_id_assigned = 1;
  /* assign labels */
  for(y_pyramid = 0; y_pyramid < py_ydim-1; y_pyramid++)
    for(x_pyramid = 0; x_pyramid < py_xdim-1; x_pyramid++){
      offset = y_pyramid*py_xdim+x_pyramid;
      if((pyramid[offset]==255)&&(labels[offset]==0)){
	for(;assigned_ids[last_id_assigned]; last_id_assigned++);
	labels[offset] = last_id_assigned++; if(last_id_assigned > 255) die(" %s - too much id# labels assigned (max 255)", __FILE__);
	assigned_ids[labels[offset]] = 1;
	recursively_assign_labels(x_pyramid, y_pyramid, labels[offset], labels, pyramid, assigned_ids_counter);
      }
    } // end foreach pyramid's element

  /* eliminate pyramid's elements that are clustered in a number less than min_cluster_elements */
  for(y_pyramid = 0; y_pyramid < py_ydim-1; y_pyramid++)
    for(x_pyramid = 0; x_pyramid < py_xdim-1; x_pyramid++){
      offset = y_pyramid*py_xdim+x_pyramid;
      id = labels[offset];
      if((assigned_ids[id])&&(assigned_ids_counter[id] < min_cluster_elements)){
	int ximage, yimage, img_position; 
	// printf("assigned_ids_counter[%d] (=%d) < min_cluster_elements (=%d)\n", id, assigned_ids_counter[id], min_cluster_elements);
	for(yimage = y_pyramid * py_factor; yimage < (y_pyramid+1)*py_factor; yimage++)
	  for(ximage = x_pyramid * py_factor; ximage < (x_pyramid+1)*py_factor; ximage++){
	    img_position = yimage * xgraphsidim + ximage;
	    buffer_8bpp[img_position] = 0;
	  }
	pyramid[offset] = labels[offset] = 0;
	// and then reset the buffer
	for(y_im = y_pyramid * py_factor; y_im < (y_pyramid+1) * py_factor; y_im ++)
	  for(x_im = x_pyramid * py_factor; x_im < (x_pyramid+1) * py_factor; x_im++){
	    im_off = y_im * xgraphsidim + x_im   +   top_row * xgraphsidim;
	    buffer_8bpp[ im_off ] = 0;
	  }
        // assigned_ids_counter[id] = assigned_ids[id] = 0; // substituted by the following two lines
	assigned_ids_counter[id]--;
	if(assigned_ids_counter[id]==0) assigned_ids[id] = 0;
      }
    }

  /* check for assignment consistency */
  for(y_pyramid = 0; y_pyramid < py_ydim-1; y_pyramid++)
    for(x_pyramid = 0; x_pyramid < py_xdim-1; x_pyramid++){
      offset = y_pyramid * py_xdim + x_pyramid;
      if((pyramid[offset]==255)&&(labels[offset]==0))
	die(" %s - ASSIGN_LABELS set pyramid element %dx%d without ID!", __FILE__, x_pyramid, y_pyramid);
      if((pyramid[offset]!=255)&&(labels[offset]!=0))
	die(" %s - ASSIGN LABELS unset pyramid element %dx%d with an ID (%d) assigned!", __FILE__, x_pyramid, y_pyramid, labels[offset]);
    }

  /*
  { // dump label mask for rows: useful code for debugging purposes
    int qualcosa;
    for(y_pyramid = 0; y_pyramid < py_ydim-1; y_pyramid++){
      qualcosa=0;
      for(x_pyramid = 0; x_pyramid < py_xdim-1; x_pyramid++){
	offset = y_pyramid * py_xdim + x_pyramid;
	if(labels[offset]!=0){
	  printf("| %d |", (int)labels[offset]);
	  qualcosa=1;
	}
      }
      if(qualcosa)printf("\n");
    }
  } // end dump label mask for rows
  */

  return;
}
/* end assign_labels */
